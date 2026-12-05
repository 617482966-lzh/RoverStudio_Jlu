// Run actual CAN status/packing/decoding functions against register objects.
// This checks software register values, not peripheral timing or CAN ACKs.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const clang = process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld = process.env.LLD ?? path.join(path.dirname(clang), 'lld.exe');
const output = path.join(root, '.validation', 'can');
fs.mkdirSync(output, { recursive: true });
const source = fs.readFileSync(path.join(root, 'HARDWARE/can.c'), 'utf8');
function extract(name, text=source) {
  const match = new RegExp(`^(?:static )?[^\\n;{}]*\\b${name}\\([^;{}]*\\)\\s*\\{`, 'm').exec(text);
  if (!match) throw new Error(`Cannot extract ${name}`);
  const start = match.index;
  let end = text.indexOf('{', start) + 1, depth = 1;
  for (; end < text.length && depth; ++end) {
    if (text[end] === '{') ++depth;
    if (text[end] === '}') --depth;
  }
  return text.slice(start, end);
}
const vehicle=fs.readFileSync(path.join(root,'BALANCE/can_vehicle.c'),'utf8');
const recharge=new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root,'AutoRecharge/AutoRecharge.c')));
const functions = [extract('CAN1_Tx_Staus'),extract('can_hw_submit'),extract('vehicle_read_le32',vehicle),extract('recharge_read_speed',recharge)].join('\n');
const harness = `
typedef unsigned char u8;
typedef unsigned int u32;
typedef int int32_t;
typedef unsigned int TickType_t;
typedef __SIZE_TYPE__ size_t;
int _fltused=0;
void *memcpy(void *dst,const void *src,size_t count) {
    u8 *d=dst; const u8 *s=src;
    while(count--) *d++=*s++;
    return dst;
}
typedef struct { u32 id; TickType_t queued_at; u8 ide,rtr,len,data[8]; } CAN_Frame;
typedef struct { u32 TIR,TDTR,TDLR,TDHR; } Mailbox;
typedef struct { u32 TSR; Mailbox sTxMailBox[3]; } MockCAN;
MockCAN registers;
#define CAN1 (&registers)
#define CAN_TSR_RQCP0 1U
#define CAN_TSR_TME0 (1U<<26)
#define CAN_TSR_TME1 (1U<<27)
#define CAN_TSR_TME2 (1U<<28)
#define CAN_TI0R_TXRQ 1U
#define CAN_ID_EXT 4U
#define CAN_RTR_REMOTE 2U
#define CAN_NO_MAILBOX 255U
${functions}
int test(void) {
    CAN_Frame frame={0};
    u8 bytes[4]={0x88,0xff,0xff,0xff};
    int i;
    registers.TSR=CAN_TSR_TME1;
    if(CAN1_Tx_Staus(1)!=4 || CAN1_Tx_Staus(0)!=0) return 1;
    registers.TSR=CAN_TSR_TME1 | (3U<<8);
    if(CAN1_Tx_Staus(1)!=7 || CAN1_Tx_Staus(0)!=0) return 2;
    registers.TSR=CAN_TSR_TME2 | (1U<<16);
    if(CAN1_Tx_Staus(2)!=5 || CAN1_Tx_Staus(1)!=0) return 3;
    if(CAN1_Tx_Staus(3)!=5) return 4;
    frame.id=0x401; frame.len=8;
    for(i=0;i<8;i++) frame.data[i]=(u8)(i+1);
    registers.TSR=CAN_TSR_TME2;
    if(can_hw_submit(&frame)!=2) return 5;
    if(registers.sTxMailBox[2].TIR!=((0x401U<<21)|1U) ||
       registers.sTxMailBox[2].TDTR!=8 ||
       registers.sTxMailBox[2].TDLR!=0x04030201U ||
       registers.sTxMailBox[2].TDHR!=0x08070605U) return 6;
    frame.id=0x12345678; frame.ide=1; frame.rtr=1;
    registers.TSR=CAN_TSR_TME0;
    if(can_hw_submit(&frame)!=0 || registers.sTxMailBox[0].TIR!=((frame.id<<3)|7U)) return 7;
    registers.TSR=0;
    if(can_hw_submit(&frame)!=255) return 8;
    if(vehicle_read_le32(bytes)!=-120) return 9;
    bytes[0]=0;bytes[1]=0;bytes[2]=0;bytes[3]=0x80;
    if((u32)vehicle_read_le32(bytes)!=0x80000000U) return 10;
    bytes[0]=0xfe;bytes[1]=0x0c;
    if(recharge_read_speed(bytes)!=-0.5f) return 11;
    return 0;
}
`;
const c = path.join(output, 'test.c');
const object = path.join(output, 'test.obj');
const executable = path.join(output, 'test.exe');
fs.writeFileSync(c, harness);
function run(program, args) {
  const result = spawnSync(program, args, { encoding: 'utf8', cwd: root });
  if (result.error || result.status !== 0)
    throw new Error(`${program}: ${result.error ?? result.stderr ?? result.stdout}`);
}
run(clang, ['-O1', '-ffreestanding', '-fno-builtin', '-c', c, '-o', object]);
run(lld, ['-flavor', 'link', '/entry:test', '/subsystem:console', '/nodefaultlib', object, `/out:${executable}`]);
const result = spawnSync(executable);
if (result.error || result.status !== 0)
  throw new Error(`CAN regression failed: ${result.error ?? `case ${result.status}`}`);
console.log('PASS: 11 CAN status and byte-order checks against the actual C functions.');
