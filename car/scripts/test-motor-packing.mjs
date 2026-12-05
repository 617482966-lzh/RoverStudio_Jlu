// Execute the actual CAN_Vehicle_PackCommand function as native C with hardware-independent
// inputs. This tests packet bytes; it does not emulate a CAN bus or STM32.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const clang = process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld = process.env.LLD ?? path.join(path.dirname(clang), 'lld.exe');
const output = path.join(root, '.validation', 'motor');
fs.mkdirSync(output, { recursive: true });
const source = new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root, 'BALANCE/can_vehicle.c')));
const start = source.indexOf('void CAN_Vehicle_PackCommand(');
const open = source.indexOf('{', start);
let depth = 1, end = open + 1;
for (; end < source.length && depth; ++end) {
  if (source[end] === '{') ++depth;
  if (source[end] === '}') --depth;
}
if (start < 0 || depth) throw new Error('Cannot extract CAN_Vehicle_PackCommand');
const functionSource = source.slice(start, end);
const harness = `
typedef unsigned char uint8_t;
typedef unsigned char u8;
typedef unsigned int u32;
typedef unsigned short uint16_t;
typedef unsigned int uint32_t;
typedef int int32_t;
#define NULL ((void*)0)
float Wheel_perimeter;
int _fltused=0;
${functionSource}
static uint32_t unpack(const uint8_t *b) {
    return (uint32_t)b[3] | ((uint32_t)b[4]<<8) |
           ((uint32_t)b[5]<<16) | ((uint32_t)b[6]<<24);
}
int test(void) {
    uint8_t b[8];
    Wheel_perimeter=1;
    CAN_Vehicle_PackCommand(0x1234,3,0.25f,8,Wheel_perimeter,'v',b);
    if (b[0]!=0x34 || b[1]!=0x12 || b[2]!=3 || b[7]!=0) return 1;
    if (unpack(b)!=120) return 2;
    CAN_Vehicle_PackCommand(15,3,-0.25f,8,Wheel_perimeter,'v',b);
    if (unpack(b)!=(uint32_t)(int32_t)-120) return 3;
    CAN_Vehicle_PackCommand(15,3,6.28f,8,Wheel_perimeter,'p',b);
    if (unpack(b)!=262144) return 4;
    Wheel_perimeter=0;
    CAN_Vehicle_PackCommand(15,3,1,8,Wheel_perimeter,'v',b);
    if (unpack(b)!=0) return 5;
    Wheel_perimeter=1;
    CAN_Vehicle_PackCommand(15,3,__builtin_nanf(""),8,Wheel_perimeter,'v',b);
    if (unpack(b)!=0) return 6;
    CAN_Vehicle_PackCommand(15,3,__builtin_inff(),8,Wheel_perimeter,'v',b);
    if (unpack(b)!=0) return 7;
    CAN_Vehicle_PackCommand(15,3,1e30f,8,Wheel_perimeter,'v',b);
    if (unpack(b)!=0) return 8;
    CAN_Vehicle_PackCommand(15,3,1,8,Wheel_perimeter,'v',NULL);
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
  throw new Error(`Motor packing regression failed: ${result.error ?? `case ${result.status}`}`);
console.log('PASS: 8 motor packing checks against the actual C function.');
