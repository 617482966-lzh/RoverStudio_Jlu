// Execute real UART RX/queue/parsing -> control takeover -> chassis kinematics
// -> RPDO3 packing in one native translation unit. The board, clock, queues and
// final CAN enqueue are mocked; no SDO monitor data or serial device is present.
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {spawnSync} from 'node:child_process';

const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const decode=file=>new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root,file)));
const serial=decode('HARDWARE/usartx.c');
const balance=decode('BALANCE/balance.c');
const system=decode('BALANCE/system.h');
const robot=decode('BALANCE/robot_select_init.h');
const vehicle=decode('BALANCE/can_vehicle.c');
function extract(source,signature) {
  const start=source.indexOf(signature);
  if(start<0)throw Error(`Missing production function ${signature}`);
  let end=source.indexOf('{',start)+1,depth=1;
  for(;end<source.length&&depth;++end){if(source[end]==='{')++depth;if(source[end]==='}')--depth;}
  if(depth)throw Error(`Unbalanced production function ${signature}`);
  return source.slice(start,end);
}
const inputStart=serial.indexOf('typedef enum {\n    INPUT_NONE');
const inputEnd=serial.indexOf('float Vz_to_Akm_Angle(',inputStart);
if(inputStart<0||inputEnd<0)throw Error('Missing production input runtime');
const inputRuntime=serial.slice(inputStart,inputEnd);

// Reuse the established input-test queue/register mocks and stimulus helpers.
// Production interpolation is resolved afresh against the current source. The
// original test body is excluded, so only this command-path suite is executed.
const inputTest=fs.readFileSync(path.join(root,'scripts/test-input.mjs'),'utf8');
const templateBegin=inputTest.indexOf('const harness = `');
const templateEnd=inputTest.indexOf('int test(void) {',templateBegin);
if(templateBegin<0||templateEnd<0)throw Error('Missing shared input mock harness');
let common=inputTest.slice(templateBegin+'const harness = `'.length,templateEnd);
common=common.replace('${runtime}',inputRuntime)
  .replace(/\$\{extract\('([^']+)'\)\}/g,(_,signature)=>extract(serial,signature));
if(common.includes('${'))throw Error('Unresolved shared mock interpolation');
const carEnum=system.match(/typedef enum\s*\{[^}]*\}\s*CarMode\s*;/)?.[0];
const motorType=system.match(/typedef struct\s*\{[^}]*\}\s*Motor_parameter\s*;/)?.[0];
if(!carEnum||!motorType)throw Error('Missing production chassis/motor declarations');
common=common.replace('#define Akm_Car 2',carEnum);
function macro(name) {
  const value=new RegExp('^#define\\s+'+name+'\\s+([-+0-9.eEfF]+)','m').exec(robot)?.[1];
  if(!value)throw Error(`Missing robot parameter ${name}`);
  return value;
}
const tableBegin=vehicle.indexOf('typedef struct {');
const tableEnd=vehicle.indexOf('u8 CAN_Vehicle_NodeId(',tableBegin);
if(tableBegin<0||tableEnd<0)throw Error('Missing production vehicle node table');
const checks=[];
function check(condition,label) {
  checks.push(label);
  return `if(!(${condition})) return ${checks.length};`;
}
const harness=`
${common}
typedef unsigned short u16;
typedef unsigned short uint16_t;
typedef signed char int8_t;
${motorType}
Motor_parameter MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
float Wheel_perimeter=${macro('Hao_WheelDiameter')}*3.14159265358979323846f;
float Wheel_spacing=${macro('Four_Mortor_wheelSpacing')};
float Axle_spacing=${macro('Four_Mortor__axlespacing')};
float Omni_turn_radiaus=0.25f,X_PARAMETER=0.5f,Y_PARAMETER=0.5f,ETS;
static unsigned unused_math,unused_smoothing;
static float atanf(float x){++unused_math;return x;}
static float sqrtf(float x){++unused_math;return x;}
static double tan(double x){++unused_math;return x;}
static void Smooth_control(float x,float y,float z){++unused_smoothing;smooth_control.VX=x;smooth_control.VY=y;smooth_control.VZ=z;}
${extract(balance,'float target_limit_float(')}
${extract(balance,'void Drive_Motor(')}
#define CAN1_MAX_TX_BATCH_FRAMES 4U
#define CAN_VEHICLE_DRIVE 0
#define CAN_VEHICLE_SPIN 1
#define CAN_VEHICLE_STOP 2
typedef struct {u32 id;u8 ide,rtr,len,data[8];} CAN1_Message;
static CAN1_Message transmitted[4];
static unsigned tx_count,tx_batches;
static u8 CAN1_Queue_LatestBatch(const CAN1_Message *frames,u8 count) {
  if(count>4)return 1;
  memcpy(transmitted,frames,count*sizeof(*frames));tx_count=count;++tx_batches;return 0;
}
${vehicle.slice(tableBegin,tableEnd)}
${extract(vehicle,'void CAN_Vehicle_PackCommand(')}
${extract(vehicle,'u8 CAN_Vehicle_Update(')}
static int32_t payload_speed(unsigned node) {
  const u8*p=transmitted[node].data+3;
  u32 bits=(u32)p[0]|((u32)p[1]<<8)|((u32)p[2]<<16)|((u32)p[3]<<24);
  int32_t value;memcpy(&value,&bits,sizeof(value));return value;
}
static int shape(void) {
  unsigned i;
  if(tx_count!=4)return 0;
  for(i=0;i<4;++i) {
    const CAN1_Message*f=&transmitted[i];
    if(f->id!=0x401U+i||f->ide||f->rtr||f->len!=7||
       f->data[0]!=0x0F||f->data[1]!=0||f->data[2]!=3||f->data[7]!=0)return 0;
  }
  return 1;
}
static int speeds(int a,int b,int c,int d) {
  return payload_speed(0)==a&&payload_speed(1)==-c&&
         payload_speed(2)==b&&payload_speed(3)==-d;
}
static void prepare(void) {
  reset_case();Car_Mode=FourWheel_Car;
  memset(&MOTOR_A,0,sizeof(MOTOR_A));memset(&MOTOR_B,0,sizeof(MOTOR_B));
  memset(&MOTOR_C,0,sizeof(MOTOR_C));memset(&MOTOR_D,0,sizeof(MOTOR_D));
  memset(transmitted,0,sizeof(transmitted));tx_count=tx_batches=0;
}
static u8 publish_targets(void) {
  Drive_Motor(Move_X,Move_Y,Move_Z);
  return CAN_Vehicle_Update(MOTOR_A.Target,MOTOR_B.Target,MOTOR_C.Target,MOTOR_D.Target,
                            Wheel_perimeter,Zero_radius_Turn);
}
static void command(u8 port,int x,int y,int z) {
  ++test_tick;frame(port,x,y,z);Control_InputProcess();publish_targets();
}
int test(void) {
  unsigned i,p;u8 a[11],b[11],c[11];TickType_t saved;
  const u8 ports[3]={0,2,3};
  const ControlSource sources[3]={INPUT_UART1,INPUT_UART3,INPUT_UART5};
  ${check('Control_InputInit()==pdPASS','Input queues initialize before exercising the real command path')}
  for(p=0;p<3;++p) {
    prepare();Input_Select(INPUT_PS2);Zero_radius_Turn=2;smooth_control.VX=1;
    Allow_Recharge=1;nav_walk=1;
    command(ports[p],10,0,0);
    ${check('input_source==sources[p]&&!PS2_ON_Flag&&!Remote_ON_Flag&&!APP_ON_Flag&&!Allow_Recharge&&!nav_walk','Each binary UART takes control away from stale PS2/recharge modes')}
    ${check('!Zero_radius_Turn&&!smooth_control.VX&&near(Move_X,.01f)&&near(MOTOR_A.Target,.01f)&&near(MOTOR_D.Target,.01f)','Serial takeover restores normal drive mode and real four-wheel targets')}
    ${check('shape()&&speeds(11,11,11,11)&&tx_batches==1','Every port produces four standard seven-byte RPDO3 commands at default 10 mm/s')}
  }
  prepare();command(2,1,0,0);
  ${check('shape()&&speeds(1,1,1,1)&&near(Move_X,.001f)','Smallest 1 mm/s command survives kinematics and integer motor-rpm packing')}
  command(2,100,0,0);
  ${check('shape()&&speeds(112,112,112,112)&&near(MOTOR_A.Target,.1f)','100 mm/s reaches all four nodes at the existing speed limit')}
  command(2,-10,0,0);
  ${check('shape()&&speeds(-11,-11,-11,-11)&&near(MOTOR_A.Target,-.01f)','Reverse command keeps signed UART and little-endian PDO directions')}
  ${check('transmitted[0].data[3]==0xF5&&transmitted[0].data[4]==0xFF&&transmitted[0].data[5]==0xFF&&transmitted[0].data[6]==0xFF','Negative 11 rpm is transmitted as signed LE32 in RPDO3 bytes3..6')}
  command(2,0,0,50);
  ${check('shape()&&MOTOR_A.Target<0&&MOTOR_B.Target<0&&MOTOR_C.Target>0&&MOTOR_D.Target>0&&speeds(-24,-24,24,24)','Positive yaw reaches differential kinematics and correct physical motor signs')}
  command(2,0,0,-50);
  ${check('shape()&&speeds(24,24,-24,-24)','Negative yaw reverses all four physical motor commands')}
  command(2,10,0,50);
  ${check('shape()&&speeds(-13,-13,35,35)','Combined translation/yaw preserves distinct left and right wheel speeds')}
  command(2,10,100,0);
  ${check('shape()&&speeds(11,11,11,11)','Unsupported lateral input does not suppress forward motion on four-wheel chassis')}
  command(2,200,0,0);
  ${check('shape()&&speeds(112,112,112,112)&&near(MOTOR_C.Target,.1f)','Existing motor speed cap remains enforced')}
  ${check('MOTOR_A.Encoder==0&&MOTOR_B.Encoder==0&&MOTOR_C.Encoder==0&&MOTOR_D.Encoder==0&&MOTOR_A.position==0&&MOTOR_D.speed==0&&payload_speed(0)!=0','No SDO or encoder feedback is needed to queue a nonzero PDO control command')}
  command(2,0,0,0);
  ${check('shape()&&speeds(0,0,0,0)&&!Move_X&&!Move_Y&&!Move_Z','An explicit stop command queues zero rpm for every node')}
  command(2,10,0,0);saved=test_tick;test_tick=saved+500;Control_InputProcess();publish_targets();
  ${check('input_source==INPUT_UART3&&shape()&&speeds(11,11,11,11)','Serial watchdog permits the exact 500 ms boundary')}
  test_tick=saved+501;Control_InputProcess();publish_targets();
  ${check('input_source==INPUT_NONE&&shape()&&speeds(0,0,0,0)&&!Zero_radius_Turn','Expired commands stop all PDO motors after 500 ms without stale modes')}
  prepare();make_frame(a,10,0,0);make_frame(b,100,0,0);make_frame(c,-100,0,0);
  for(i=0;i<5;++i)byte(0,a[i]);for(i=0;i<11;++i)byte(2,b[i]);for(i=0;i<6;++i)byte(3,c[i]);
  Control_InputProcess();publish_targets();
  ${check('input_source==INPUT_UART3&&input_parser[0].count==5&&input_parser[3].count==6&&shape()&&speeds(112,112,112,112)','Interleaved partial UART1/UART5 bytes cannot corrupt a complete UART3 command')}
  ++test_tick;for(i=5;i<11;++i)byte(0,a[i]);Control_InputProcess();publish_targets();
  ${check('input_source==INPUT_UART1&&input_parser[3].count==6&&shape()&&speeds(11,11,11,11)','Completing UART1 uses its independent parser and takes control')}
  ++test_tick;for(i=6;i<11;++i)byte(3,c[i]);Control_InputProcess();publish_targets();
  ${check('input_source==INPUT_UART5&&shape()&&speeds(-112,-112,-112,-112)','Completing UART5 preserves its original negative frame and takes control')}
  prepare();ps2(PSB_START,100);
  ${check('input_source==INPUT_PS2&&PS2_ON_Flag','Existing Start plus forward PS2 gesture remains a valid control source')}
  Zero_radius_Turn=2;command(0,10,0,0);
  ${check('input_source==INPUT_UART1&&!PS2_ON_Flag&&!Zero_radius_Turn&&shape()&&speeds(11,11,11,11)','Valid serial motion exits PS2 neutral-stop mode and sends nonzero PDO')}
  ps2(0,100);publish_targets();
  ${check('input_source==INPUT_UART1&&shape()&&speeds(11,11,11,11)','A continuously held old PS2 command cannot steal UART motion repeatedly')}
  ps2(PSB_START,100);
  ${check('input_source==INPUT_PS2&&PS2_ON_Flag','A fresh Start edge still permits explicit PS2 takeover')}
  Zero_radius_Turn=2;command(3,-10,0,0);
  ${check('input_source==INPUT_UART5&&!PS2_ON_Flag&&!Zero_radius_Turn&&shape()&&speeds(-11,-11,-11,-11)','Serial can reclaim motion after a second PS2 switch without dead mode')}
  prepare();SysVal.Time_count=999;command(2,10,0,0);
  ${check('input_source==INPUT_NONE&&shape()&&speeds(0,0,0,0)','Motion remains blocked during the documented ten-second startup interval')}
  SysVal.Time_count=1000;command(2,10,0,0);
  ${check('input_source==INPUT_UART3&&shape()&&speeds(11,11,11,11)','A new command is accepted as soon as the startup interval completes')}
  prepare();make_frame(a,10,0,0);a[9]^=1;for(i=0;i<11;++i)byte(2,a[i]);Control_InputProcess();publish_targets();
  ${check('input_source==INPUT_NONE&&shape()&&speeds(0,0,0,0)','Bad XOR frames cannot produce motor motion')}
  command(2,10,0,0);
  ${check('input_source==INPUT_UART3&&shape()&&speeds(11,11,11,11)','A damaged frame does not prevent the following valid motion command')}
  ${check('unused_math==0&&unused_smoothing==0','Four-wheel test paths execute no unrelated mocked steering or smoothing math')}
  return 0;
}
`;
const output=path.join(root,'.validation/motion-command-path');
fs.mkdirSync(output,{recursive:true});
const c=path.join(output,'test.c'),object=path.join(output,'test.obj'),executable=path.join(output,'test.exe');
fs.writeFileSync(c,harness);
const clang=process.env.CLANG??'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD??path.join(path.dirname(clang),'lld.exe');
for(const [program,args] of [[clang,['-O1','-ffreestanding','-fno-builtin','-c',c,'-o',object]],
  [lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',object,'/out:'+executable]]]) {
  const result=spawnSync(program,args,{cwd:root,encoding:'utf8'});
  if(result.error||result.status!==0)throw Error(`${program}: ${result.error??result.stderr??result.stdout}`);
}
const result=spawnSync(executable);
if(result.error||result.status!==0)
  throw Error(`Motion command path case ${result.status}: ${checks[result.status-1]??result.error}`);
console.log(`PASS: ${checks.length} motion command path checks against production C (UART1/3/5 -> takeover -> real four-wheel kinematics -> 7-byte RPDO3; no SDO dependency).`);
