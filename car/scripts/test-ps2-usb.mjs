// Execute production USB HID state/decoder/PS2 publication code as native C.
// Hardware, USB host transport and the RTOS clock are mocked; no board I/O.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const read = file => new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root, file)));
const hid = read('HARDWARE/USB/STM32_USB_HOST_Library/Class/HID/src/usbh_hid_core.c');
const joy = read('HARDWARE/USB/USB_APP/usbh_hid_joy.c');
const ps2 = read('HARDWARE/pstwo.c');
function extract(source, name) {
  const match = new RegExp(`^(?:static\\s+)?(?:void|USBH_Status)\\s+${name}\\s*\\([^;{}]*\\)\\s*\\{`, 'm').exec(source);
  if (!match) throw new Error(`Missing production function ${name}`);
  let end = source.indexOf('{', match.index) + 1, depth = 1;
  for (; end < source.length && depth; ++end) {
    if (source[end] === '{') ++depth;
    if (source[end] === '}') --depth;
  }
  if (depth) throw new Error(`Unbalanced production function ${name}`);
  return source.slice(match.index, end);
}

const functions = [
  extract(ps2, 'USB_PS2_TransportAlive'),
  extract(joy, 'JOY_Init'), extract(joy, 'ps2_set_bit'), extract(joy, 'JOY_Decode'),
  extract(hid, 'USBH_HID_Handle'), extract(ps2, 'USB_PS2_Read'),
  extract(ps2, 'pstwo_task').replace('while(1)', 'while(test_task_steps<test_task_limit)')
].join('\n');

const harness = `
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int u32;
typedef unsigned int uint32_t;
typedef unsigned int TickType_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
#define TRUE 1
#define debug_ps2_data 0
#define Normal_PS2 1
#define _2_4G_Android_PS2 2
#define _2_4G_PC_PS2 3
#define V1_0 1
#define V1_1 2
#define pdMS_TO_TICKS(x) (x)
enum { HID_IDLE, HID_SEND_DATA, HID_GET_DATA, HID_SYNC, HID_POLL };
typedef enum { URB_IDLE, URB_DONE, URB_NOTREADY, URB_ERROR, URB_STALL } URB_STATE;
typedef enum { HC_IDLE, HC_XFRC, HC_NAK, HC_STALL, HC_DATATGLERR } HC_STATUS;
typedef enum { USBH_OK, USBH_BUSY, USBH_FAIL } USBH_Status;
typedef struct { struct { HC_STATUS HC_Status[8]; } host; } USB_OTG_CORE_HANDLE;
typedef struct { int gState; } USBH_HOST;
typedef struct { void (*Init)(void); void (*Decode)(u8*); } HID_cb_TypeDef;
typedef struct {
    u8 buff[64],hc_num_in,hc_num_out,state,ep_addr;
    u16 length,poll,timer;
    HID_cb_TypeDef *cb;
} HID_Machine_TypeDef;
typedef struct {u8 LX,LY,RX,RY;u16 KeyState;} PS2_TypeDef;
typedef struct {TickType_t tick;u8 connected,key,lx,ly,rx,ry;TickType_t report_tick;} ControlPS2Sample;
typedef struct {u32 service_calls,transport_events,valid_reports,invalid_reports;u16 report_length;u8 host_state,urb_state,channel_state;} USB_PS2_Diagnostics;
USB_OTG_CORE_HANDLE USB_OTG_Core_dev;
USBH_HOST USB_Host;
HID_Machine_TypeDef HID_Machine;
PS2_TypeDef ps2_data;
volatile USB_PS2_Diagnostics UsbPs2Diagnostics;
u8 usb_ps2_ready,ps2_type,start_toggle;
TickType_t usb_ps2_last_report,usb_ps2_last_transport,test_tick;
u32 test_frame,test_xfer,decode_calls,receive_calls,host_calls,publish_calls,legacy_calls;
u32 test_task_steps,test_task_limit;
URB_STATE test_urb;
USBH_Status clear_status;
ControlPS2Sample published;
struct {int HardWare_Ver;} SysVal;
int device_connected=1,even_frame=1,_fltused;
static void *memset(void*d,int value,size_t n){u8*p=d;while(n--)*p++=(u8)value;return d;}
TickType_t xTaskGetTickCount(void){return test_tick;}
void vTaskDelay(TickType_t ticks){test_tick+=ticks;++test_task_steps;}
uint32_t HCD_GetXferCnt(USB_OTG_CORE_HANDLE*p,u8 ch){(void)p;(void)ch;return test_xfer;}
URB_STATE HCD_GetURB_State(USB_OTG_CORE_HANDLE*p,u8 ch){(void)p;(void)ch;return test_urb;}
HC_STATUS HCD_GetHCState(USB_OTG_CORE_HANDLE*p,u8 ch){return p->host.HC_Status[ch];}
uint32_t HCD_GetCurrentFrame(USB_OTG_CORE_HANDLE*p){(void)p;return test_frame;}
int HCD_IsDeviceConnected(USB_OTG_CORE_HANDLE*p){(void)p;return device_connected;}
int USB_OTG_IsEvenFrame(USB_OTG_CORE_HANDLE*p){(void)p;return even_frame;}
USBH_Status USBH_InterruptReceiveData(USB_OTG_CORE_HANDLE*p,u8*b,u8 len,u8 ch){
    (void)b;(void)len;(void)ch;++receive_calls;test_urb=URB_IDLE;
    if(p->host.HC_Status[ch]!=HC_IDLE) return USBH_FAIL;
    return USBH_OK;
}
USBH_Status USBH_ClrFeature(USB_OTG_CORE_HANDLE*p,USBH_HOST*h,u8 ep,u8 ch){(void)p;(void)h;(void)ep;(void)ch;return clear_status;}
void USBH_Process(USB_OTG_CORE_HANDLE*p,USBH_HOST*h){(void)p;(void)h;++host_calls;}
u8 USB_PS2_DataKey(void){return (ps2_data.KeyState&(1U<<3)) ? 4 : 0;}
void Control_PS2Publish(const ControlPS2Sample*s){published=*s;++publish_calls;}
void PS2_Read(void){++legacy_calls;}
${functions}
static void decoded(u8 *data){++decode_calls;JOY_Decode(data);}
HID_cb_TypeDef cb={JOY_Init,decoded};
static void reset(void){
    test_tick+=1000;test_frame=100;test_xfer=7;test_urb=URB_IDLE;
    decode_calls=receive_calls=host_calls=publish_calls=legacy_calls=0;
    test_task_steps=0;test_task_limit=0;clear_status=USBH_OK;device_connected=1;
    memset(&UsbPs2Diagnostics,0,sizeof(UsbPs2Diagnostics));
    memset(&HID_Machine,0,sizeof(HID_Machine));
    memset(&USB_OTG_Core_dev,0,sizeof(USB_OTG_Core_dev));
    HID_Machine.cb=&cb;HID_Machine.state=HID_POLL;HID_Machine.poll=10;HID_Machine.timer=90;
    HID_Machine.buff[1]=HID_Machine.buff[2]=HID_Machine.buff[3]=HID_Machine.buff[4]=128;
    HID_Machine.buff[5]=0x0f;ps2_type=Normal_PS2;start_toggle=1;JOY_Init();
}
int test(void){
    TickType_t before;
    reset();test_urb=URB_DONE;USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(decode_calls!=1||!usb_ps2_ready||HID_Machine.state!=HID_GET_DATA) return 1;
    USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(receive_calls!=1||test_urb!=URB_IDLE||start_toggle!=1) return 2;
    reset();HID_Machine.timer=100;test_urb=URB_DONE;
    USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(decode_calls!=1||UsbPs2Diagnostics.valid_reports!=1) return 3;
    reset();HID_Machine.timer=100;USB_OTG_Core_dev.host.HC_Status[0]=HC_NAK;
    USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);before=usb_ps2_last_transport;
    ++test_tick;USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(UsbPs2Diagnostics.transport_events!=1||usb_ps2_last_transport!=before||usb_ps2_last_report) return 4;
    reset();HID_Machine.state=HID_GET_DATA;USB_OTG_Core_dev.host.HC_Status[0]=HC_NAK;
    USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(USB_OTG_Core_dev.host.HC_Status[0]!=HC_IDLE||receive_calls!=1) return 5;
    reset();HID_Machine.timer=65530;test_frame=4;test_urb=URB_DONE;
    USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(decode_calls!=1||HID_Machine.state!=HID_GET_DATA) return 6;
    reset();ps2_type=_2_4G_Android_PS2;test_xfer=13;HID_Machine.buff[12]=0;HID_Machine.buff[13]=0x7f;
    JOY_Decode(HID_Machine.buff);
    if(!usb_ps2_ready||ps2_data.RY!=127||HID_Machine.buff[13]!=0x7f) return 7;
    reset();ps2_type=_2_4G_Android_PS2;test_xfer=14;HID_Machine.buff[12]=42;HID_Machine.buff[13]=1;
    JOY_Decode(HID_Machine.buff);
    if(!usb_ps2_ready||ps2_data.RY!=213) return 8;
    reset();JOY_Decode(HID_Machine.buff);before=usb_ps2_last_report;
    ++test_tick;test_xfer=6;JOY_Decode(HID_Machine.buff);
    if(UsbPs2Diagnostics.invalid_reports!=1||usb_ps2_last_report!=before||!usb_ps2_ready) return 9;
    reset();test_xfer=65;JOY_Decode(HID_Machine.buff);
    if(usb_ps2_ready||UsbPs2Diagnostics.invalid_reports!=1) return 10;
    reset();ps2_type=_2_4G_PC_PS2;HID_Machine.buff[1]=2;HID_Machine.buff[2]=15;HID_Machine.buff[3]=91;HID_Machine.buff[4]=92;HID_Machine.buff[5]=93;HID_Machine.buff[6]=94;
    JOY_Decode(HID_Machine.buff);
    if(!usb_ps2_ready||!(ps2_data.KeyState&8)||ps2_data.LX!=91||ps2_data.RY!=94) return 11;
    reset();ps2_type=0;JOY_Decode(HID_Machine.buff);
    if(usb_ps2_ready||UsbPs2Diagnostics.valid_reports||UsbPs2Diagnostics.invalid_reports!=1) return 12;
    reset();test_urb=URB_STALL;clear_status=USBH_BUSY;USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(HID_Machine.state!=HID_POLL||UsbPs2Diagnostics.transport_events) return 13;
    clear_status=USBH_OK;USBH_HID_Handle(&USB_OTG_Core_dev,&USB_Host);
    if(HID_Machine.state!=HID_GET_DATA) return 14;
    reset();JOY_Decode(HID_Machine.buff);before=usb_ps2_last_report;
    test_tick+=100;USB_PS2_TransportAlive();USB_PS2_Read();
    if(!published.connected||published.tick!=test_tick||published.report_tick!=before) return 15;
    device_connected=0;++test_tick;USB_PS2_Read();
    if(published.connected||published.lx!=128||published.key) return 16;
    reset();SysVal.HardWare_Ver=V1_1;test_task_limit=40;pstwo_task(NULL);
    if(host_calls!=40||UsbPs2Diagnostics.service_calls!=40||publish_calls<3||publish_calls>5) return 17;
    reset();SysVal.HardWare_Ver=V1_0;test_task_limit=30;pstwo_task(NULL);
    if(legacy_calls!=2||host_calls) return 18;
    return 0;
}
`;

const output=path.join(root,'.validation','ps2-usb');fs.mkdirSync(output,{recursive:true});
const c=path.join(output,'test.c'),object=path.join(output,'test.obj'),exe=path.join(output,'test.exe');
fs.writeFileSync(c,harness);
const clang=process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD ?? path.join(path.dirname(clang),'lld.exe');
for(const [program,args] of [[clang,['-O1','-ffreestanding','-fno-builtin','-c',c,'-o',object]],[lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',object,`/out:${exe}`]],[exe,[]]]){
  const result=spawnSync(program,args,{encoding:'utf8',cwd:root});
  if(result.error||result.status!==0) throw new Error(`${program}: ${result.error ?? `exit ${result.status}`}\n${result.stdout}\n${result.stderr}`);
}
console.log('PASS: 18 USB PS2 checks against production HID state, report decoder and task service code.');
