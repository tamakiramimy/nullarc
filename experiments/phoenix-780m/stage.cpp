// SPDX-License-Identifier: MIT
// Selector 125 uses scalar[3], inline bytes, scalar[4] in PhxNativeClient::doVcnStageFw.
#include <IOKit/IOKitLib.h>
#include <CommonCrypto/CommonDigest.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>
#include <vector>
#include <array>
#include <algorithm>
#include <stdexcept>
#include "phxbringup/PhxNativeABI.h"
#include "phxbringup/PhxVcnABI.h"
#include "amd/rdna3_vcn_firmware.h"
using Reply=std::array<uint64_t,4>;
static void check(bool ok,const char *reason){if(!ok)throw std::runtime_error(reason);}
static int gate(const char *key){
    int v=-1;size_t n=sizeof v;
    check(!sysctlbyname(key,&v,&n,nullptr,0)&&n==sizeof v,"missing VCN sysctl");
    return v;
}
struct Client {
    io_connect_t c=0;
    ~Client(){if(c)IOServiceClose(c);}
    void connect(){
        auto svc=IOServiceGetMatchingService(kIOMainPortDefault,IOServiceMatching("PhxBringup"));
        check(svc,"no service");auto r=IOServiceOpen(svc,mach_task_self(),PHXN_UC_TYPE,&c);IOObjectRelease(svc);
        check(!r,"IOServiceOpen");
        uint64_t in[]={PHXN_ABI_VERSION,PHXN_HELLO_F_MINOR};Reply out{};uint32_t n=4;
        check(!IOConnectCallScalarMethod(c,PHXN_SEL_HELLO,in,2,out.data(),&n)&&n==4,"hello failed");
        printf("ABI %llu.%llu build %llu\n",out[0]&255,out[0]>>16,out[1]);
        check(out[0]==(1|(12<<16))&&out[1]==36,"requires VCN v2 build 36; refused before selector 125");
        check(!gate("debug.phx_vcn_vt")&&!gate("debug.phx_vcn_ctx_active"),"active VCN gate or contexts");
    }
    Reply operator()(unsigned op,unsigned off,unsigned size,const uint8_t *p){
        Reply out{};uint32_t n=4;uint64_t in[]={op,off,size};
        auto r=IOConnectCallMethod(c,PHXN_SEL_VCN_STAGE_FW,in,3,p,p?size:0,out.data(),&n,nullptr,nullptr);
        if(r)fprintf(stderr,"op=%u offset=%x error=%08x\n",op,off,r);
        check(!r&&n==4,"selector 125");return out;
    }
};
constexpr unsigned start=0x900000;
template<class Call> void stage(Call &call,const uint8_t *p,unsigned bytes){
    check(bytes==403600 && start+bytes<=PHX_VRAM_FWBUF_SIZE,"bad bounds");
    Reply latch=call(3,0,0,nullptr);
    check(!latch[0]&&!latch[1]&&!latch[2],"firmware already latched");
    unsigned chunks=0;
    for(unsigned pos=0;pos<bytes;){
        unsigned n=std::min(4096u,bytes-pos);
        check(!call(1,start+pos,n,p+pos)[0],"staging failed");pos+=n;++chunks;
    }
    auto out=call(2,start,bytes,nullptr);
    auto addr=(out[3]<<32)|out[2];
    check(!out[0]&&addr,"PSP rejected VCN");
    latch=call(3,0,0,nullptr);
    check(latch[0]==1&&latch[1]==addr&&latch[2]==bytes,"latch mismatch");
    printf("verified chunks=%u payload=%u\n",chunks,bytes);
}
int main(int argc,char **argv) try {
    if(argc==2&&!strcmp(argv[1],"probe")){Client c;c.connect();return 0;}
    check(argc==3,"usage: probe | check file | stage file");
    std::vector<uint8_t> fw(403856);
    auto fp=fopen(argv[2],"rb");check(fp,"open");
    check(fread(fw.data(),1,fw.size(),fp)==fw.size()&&fgetc(fp)==EOF&&!ferror(fp),"length");fclose(fp);
    unsigned char digest[32];char hex[65];
    CC_SHA256(fw.data(),fw.size(),digest);
    for(int i=0;i<32;i++)snprintf(hex+2*i,3,"%02x",digest[i]);
    check(!strcmp(hex,"5633a5212d41e1f3932c1e7e630b1f2c8c4d27bc53ce8149c3be75d1d832053c"),"SHA256 mismatch");
    rdna3::VcnFirmwareImage im{};
    check(rdna3::vcn_firmware_image_parse("vcn_4_0_2.bin",fw.data(),fw.size(),{{4,0,2},"vcn_4_0_2.bin"},im),"firmware header");
    auto payload=fw.data()+im.payload_offset;
    if(!strcmp(argv[1],"check")){
        puts("offline selector 125 replay, no hardware");
        std::vector<uint8_t> buf;bool loaded=false;
        auto mock=[&](unsigned op,unsigned off,unsigned n,const uint8_t *p)->Reply{
            if(op==3)return loaded?Reply{1,0x123400000ull,buf.size(),0}:Reply{};
            if(op==1){check(n<=4096&&p&&off==start+buf.size(),"chunk");buf.insert(buf.end(),p,p+n);return {};}
            check(op==2&&!p&&off==start&&n==buf.size()&&!memcmp(buf.data(),payload,n),"load mismatch");
            loaded=true;return {0,0,0x23400000,1};
        };
        stage(mock,payload,im.payload_size);return 0;
    }
    check(!strcmp(argv[1],"stage")&&geteuid()==0,"stage requires root");
    Client c;c.connect();stage(c,payload,im.payload_size);return 0;
}catch(const std::exception &e){fprintf(stderr,"%s\n",e.what());return 1;}
