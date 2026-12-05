// Production C packing for legacy/E1/E2/E3, with only snapshots and DMA mocked.
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawnSync} from 'node:child_process';
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const clang=process.env.CLANG??'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD??path.join(path.dirname(clang),'lld.exe');
const out=path.join(root,'.validation','can-telemetry');fs.mkdirSync(out,{recursive:true});
const source=fs.readFileSync(path.join(root,'HARDWARE/can_telemetry.c'),'utf8').replace(/^#include[^\n]*\n/gm,'');
const header=fs.readFileSync(path.join(root,'HARDWARE/can_telemetry.h'),'utf8');
const macros=header.split(/\r?\n/).filter(s=>/^#define CAN_(?:TELEMETRY|SDO_.*TELEMETRY)_/.test(s)).join('\n');
const sdo=fs.readFileSync(path.join(root,'BALANCE/can_sdo.h'),'utf8');
const def=fs.readFileSync(path.join(root,'BALANCE/can_sdo_objects.def'),'utf8');
const objects=[...def.matchAll(/^SDO_OBJECT\(\s*\w+,\s*(0x\w+),\s*(\d+),\s*(\d+),\s*(\d+)\)/gm)];
if(objects.length!==47)throw Error('Review catalog count');
function structure(name){const m=new RegExp('typedef struct \\{[^{}]*\\} '+name+';').exec(sdo);if(!m)throw Error(name);return m[0];}
const checks=[];function check(c,label){checks.push(label);return `if(!(${c}))return ${checks.length};`;}
const common=`
typedef unsigned char u8;typedef unsigned short u16;typedef unsigned int u32;
typedef unsigned short uint16_t;typedef int int32_t;typedef unsigned int TickType_t;
typedef unsigned long long size_t;int _fltused=0;
#define configTICK_RATE_HZ 1000U
#define pdMS_TO_TICKS(x) (x)
#define CAN_SDO_FRESH_MS 500U
#define CAN_SDO_OBJECT_COUNT 47U
#define CAN_SDO_DYNAMIC_COUNT 12U
${macros}
${structure('CAN_SDO_Object')}
${structure('CAN_SDO_Value')}
${structure('CAN_SDO_MotorSnapshot')}
const CAN_SDO_Object CAN_SDO_Objects[47]={${objects.map(m=>`{${m[1]},${m[2]},${m[3]},${m[4]}}`).join(',')}};
typedef struct{u8 node_id[4];int32_t position[4],velocity_raw[4];float wheel_speed[4];u8 received_mask,fresh_mask;}CAN_VehicleFeedback;
typedef struct{u8 buffer[24];}SEND_DATA;SEND_DATA Send_Data;
void*memcpy(void*d,const void*s,size_t n){u8*o=d;const u8*i=s;while(n--)*o++=*i++;return d;}
void*memset(void*d,int x,size_t n){u8*o=d;while(n--)*o++=(u8)x;return d;}
float Wheel_perimeter=1;
static CAN_VehicleFeedback vehicle;
static CAN_SDO_MotorSnapshot samples[4];
static unsigned vehicle_reads,sdo_reads,submits,submitted_length;
static u8 submitted[512],advance;
static const u8 nodes[4]={1,3,2,4};
static TickType_t ticks=1000;
static TickType_t xTaskGetTickCount(void){return ticks;}
static u8 CAN_Vehicle_NodeId(u8 i){return i<4?nodes[i]:0;}
static u8 CAN_Vehicle_ReadFeedback(float p,CAN_VehicleFeedback*s){(void)p;++vehicle_reads;*s=vehicle;return s->fresh_mask;}
static u8 CAN_SDO_ReadMotor(u8 i,CAN_SDO_MotorSnapshot*s){++sdo_reads;if(i>=4)return 0;*s=samples[i];if(advance)++ticks;return 1;}
static u8 UART_Telemetry_Submit(const u8*b,u16 n){++submits;submitted_length=n;if(n>512)return 0;memcpy(submitted,b,n);return 1;}
${source}
static u32 le32(const u8*p){return (u32)p[0]|((u32)p[1]<<8)|((u32)p[2]<<16)|((u32)p[3]<<24);}
static u16 le16(const u8*p){return (u16)(p[0]|((u16)p[1]<<8));}
static int be16(const u8*p){unsigned x=((unsigned)p[0]<<8)|p[1];return x>=32768?(int)x-65536:(int)x;}
static int valid_e1(const u8*p){unsigned i;u8 sum=0;for(i=0;i<50;++i)sum^=p[i];return p[0]==0x7E&&p[1]==0xE1&&p[2]==1&&p[3]==52&&p[50]==sum&&p[51]==0x7F;}
#if CAN_VEHICLE_ENABLED
static int valid_sdo(const u8*p,u16 n,u8 kind){return p[0]==0x7E&&p[1]==kind&&p[2]==1&&le16(p+3)==n&&p[n-1]==0x7F&&le16(p+n-3)==telemetry_crc16(p,n-3);}
#endif
`;
const enabled=`int test(void){u8 a[52],b[250],c[82];unsigned i,t,n;
${check('!CAN_Telemetry_Pack(0)&&!vehicle_reads','NULL E1 rejects without snapshot')}
${check('CAN_Telemetry_Pack(a)&&valid_e1(a)&&!a[4]&&!a[5]','E1 empty state has valid framing')}
for(i=0;i<4;++i){vehicle.node_id[i]=nodes[i];vehicle.position[i]=-1;vehicle.velocity_raw[i]=-600;vehicle.wheel_speed[i]=i%2?-0.1259f:0.1259f;}vehicle.received_mask=15;vehicle.fresh_mask=5;
CAN_Telemetry_Pack(a);
${check('a[4]==15&&a[5]==5&&a[6]==1&&a[15]==3&&a[24]==2&&a[33]==4&&le32(a+7)==0xFFFFFFFFu&&le32(a+11)==(u32)-600','E1 maps target nodes and signed LE values')}
${check('be16(a+42)==125&&be16(a+44)==-125&&valid_e1(a)','E1 wheel mm/s signed big endian')}
vehicle.wheel_speed[0]=100;vehicle.wheel_speed[1]=-100;{union{u32 bits;float value;}x={0x7fc00000u};vehicle.wheel_speed[2]=x.value;x.bits=0x7f800000u;vehicle.wheel_speed[3]=x.value;}CAN_Telemetry_Pack(a);
${check('be16(a+42)==32767&&be16(a+44)==-32768&&be16(a+46)==0&&be16(a+48)==32767','E1 clamps extremes and NaN')}
${check('telemetry_crc16((const u8*)"123456789",9)==0x29B1','CCITT-FALSE known vector')}
${check('!CAN_Telemetry_PackDynamic(0,1,1000)&&!CAN_Telemetry_PackObject(0,1,1000,0)&&!CAN_Telemetry_PackObject(c,1,1000,47)','SDO NULL and field bounds')}
n=sdo_reads;CAN_Telemetry_PackDynamic(b,0x12345678u,1000);
${check('sdo_reads==n+4&&valid_sdo(b,250,0xE2)&&le32(b+5)==0x12345678u&&le32(b+9)==1000&&b[13]==12&&b[14]==4','E2 length header sequence time dimensions')}
${check('b[15]==1&&b[73]==3&&b[131]==2&&b[189]==4&&!le16(b+16)&&!le16(b+18)','E2 no-sample masks and node order')}
for(t=0;t<4;++t)for(i=0;i<12;++i){CAN_SDO_Value*v=&samples[t].values[i];v->valid=1;v->width=CAN_SDO_Objects[i].width;v->raw=i;v->updated=500;}
samples[0].values[0].raw=0x80000000u;samples[0].values[1].raw=(u32)-600;samples[0].values[9].raw=(u32)-1;samples[0].values[2].unsupported=1;samples[0].values[2].abort_code=0x06020000u;samples[0].values[3].updated=499;
CAN_Telemetry_PackDynamic(b,7,1000);
${check('le16(b+16)==(0xFFF^4)&&le16(b+18)==(0xFFF^4^8)&&le16(b+20)==4','E2 valid fresh and unsupported with 500ms boundary')}
${check('le32(b+25)==0x80000000u&&le32(b+29)==(u32)-600&&le32(b+61)==(u32)-1','E2 raw int32 sign extensions retained')}
${check('((b[22]|((u32)b[23]<<8)|((u32)b[24]<<16))&63)==(3|(1<<2)|(1<<4))&&valid_sdo(b,250,0xE2)','E2 actual-width bit packing and CRC')}
samples[0].values[4].width=0;CAN_Telemetry_PackDynamic(b,8,1000);
${check('!(le16(b+16)&16)&&!(le16(b+18)&16)','E2 invalid width cannot be valid')}
samples[0].values[0].updated=0xFFFFFFF0u;ticks=20;CAN_Telemetry_PackDynamic(b,9,20);
${check('le16(b+18)&1','E2 freshness handles tick wrap')}
memset(samples,0,sizeof(samples));ticks=1000;advance=1;samples[0].values[0].valid=1;samples[0].values[0].width=4;samples[0].values[0].updated=1001;CAN_Telemetry_PackDynamic(b,10,1000);advance=0;
${check('le16(b+18)&1','Freshness time sampled after coherent state read')}
memset(samples,0,sizeof(samples));ticks=1000;CAN_Telemetry_PackObject(c,99,1000,46);
${check('valid_sdo(c,82,0xE3)&&c[13]==46&&le16(c+14)==0x6063&&c[17]==1&&c[18]==4','E3 catalog identity dimensions and CRC')}
${check('c[19]==1&&c[34]==3&&c[49]==2&&c[64]==4&&!c[20]&&!c[21]&&le32(c+26)==0xFFFFFFFFu','E3 never-successful state has unknown age')}
for(t=0;t<4;++t){CAN_SDO_Value*v=&samples[t].values[2];v->valid=1;v->width=2;v->raw=2000+t;v->updated=500;}samples[1].values[2].updated=499;samples[2].values[2].unsupported=1;samples[2].values[2].abort_code=0x06090011u;CAN_Telemetry_PackObject(c,100,1000,2);
${check('c[20]==3&&c[35]==1&&c[50]==4&&le32(c+22)==2000&&le32(c+26)==500&&le32(c+56)==500&&le32(c+60)==0x06090011u&&valid_sdo(c,82,0xE3)','E3 raw values age unsupported abort and stale flags')}
for(i=0;i<24;++i)Send_Data.buffer[i]=(u8)(i+1);ticks=1234;n=submits;CAN_Telemetry_Send();
${check('submits==n+1&&submitted_length==408&&submitted[0]==1&&submitted[23]==24','One combined DMA job preserves exact legacy bytes')}
${check('valid_e1(submitted+24)&&valid_sdo(submitted+76,250,0xE2)&&valid_sdo(submitted+326,82,0xE3)','Combined job includes all independent frames')}
${check('le32(submitted+81)==0&&le32(submitted+331)==0&&le32(submitted+85)==1234&&le32(submitted+335)==1234&&!submitted[339]','E2 E3 share sequence timestamp and initial cursor')}
CAN_Telemetry_Send();
${check('le32(submitted+81)==1&&le32(submitted+331)==1&&submitted[339]==1','Sequence and object cursor advance once per job')}
for(i=0;i<46;++i)CAN_Telemetry_Send();
${check('le32(submitted+81)==47&&!submitted[339]','E3 cursor visits entire catalog before wrapping')}
return 0;}`;
const onCount=checks.length;
const disabled=`int test(void){u8 a[52],b[250],c[82];unsigned i;memset(a,0xA5,52);memset(b,0xA5,250);memset(c,0xA5,82);
${check('!CAN_Telemetry_Pack(a)&&!CAN_Telemetry_PackDynamic(b,0,0)&&!CAN_Telemetry_PackObject(c,0,0,0)&&!vehicle_reads&&!sdo_reads','Disabled CAN reads no snapshots or extensions')}
${check('a[0]==0xA5&&a[51]==0xA5&&b[0]==0xA5&&b[249]==0xA5&&c[0]==0xA5&&c[81]==0xA5','Disabled packers preserve caller bytes')}
for(i=0;i<24;++i)Send_Data.buffer[i]=(u8)i;CAN_Telemetry_Send();
${check('submits==1&&submitted_length==24&&submitted[0]==0&&submitted[23]==23','Disabled CAN still submits original 24 bytes through DMA')}
return 0;}`;
for(const[name,flag,test]of[['enabled',1,enabled],['disabled',0,disabled]]){
const c=path.join(out,name+'.c'),obj=path.join(out,name+'.obj'),exe=path.join(out,name+'.exe');fs.writeFileSync(c,`#define CAN_VEHICLE_ENABLED ${flag}\n${common}\n${test}`);
for(const[p,a]of[[clang,['-O1','-ffreestanding','-fno-builtin','-c',c,'-o',obj]],[lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',obj,'/out:'+exe]]]){const r=spawnSync(p,a,{cwd:root,encoding:'utf8'});if(r.error||r.status!==0)throw Error(r.error??r.stderr??r.stdout);}
const r=spawnSync(exe);if(r.error||r.status!==0)throw Error(`CAN telemetry ${name} case ${r.status}: ${checks[r.status-1]??r.error}`);
}
console.log(`PASS: ${checks.length} CAN telemetry checks (${onCount} enabled, ${checks.length-onCount} disabled; E1/E2/E3, CRC and combined DMA).`);
