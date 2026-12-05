// Execute production telemetry packing and all three UART send loops as native C.
// Hardware, sensor samples and unused curved-Ackermann math calls are mocked;
// frame bytes, checksum functions and send loops come from the firmware source.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const clang = process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld = process.env.LLD ?? path.join(path.dirname(clang), 'lld.exe');
const output = path.join(root, '.validation', 'serial-feedback');
fs.mkdirSync(output, { recursive: true });
const sourcePath = process.env.SERIAL_FEEDBACK_SOURCE ?? path.join(root, 'HARDWARE/usartx.c');
const decode = file => new TextDecoder('gb18030').decode(fs.readFileSync(file));
const source = decode(sourcePath);
const header = decode(path.join(root, 'HARDWARE/usartx.h'));
function extract(signature) {
  const start = source.indexOf(signature);
  if (start < 0) throw new Error(`Cannot find ${signature} in ${sourcePath}`);
  const open = source.indexOf('{', start);
  let depth = 1, end = open + 1;
  for (; end < source.length && depth; ++end) {
    if (source[end] === '{') ++depth;
    if (source[end] === '}') --depth;
  }
  if (depth) throw new Error(`Cannot extract ${signature}`);
  return source.slice(start, end);
}
const typesStart = header.indexOf('typedef struct __Mpu6050_Data_');
const typesEnd = header.indexOf('void data_task(', typesStart);
if (typesStart < 0 || typesEnd < 0) throw new Error('Cannot find production serial structures');
const types = header.slice(typesStart, typesEnd);
const defines = header.split(/\r?\n/).filter(line => /^#define\s+(?:FRAME_HEADER|FRAME_TAIL|SEND_DATA_SIZE|RECEIVE_DATA_SIZE|AutoCharge_HEADER|AutoCharge_TAIL|AutoCharge_DATA_SIZE)\s/.test(line)).join('\n');
const checks = [];
function check(condition, label) {
  checks.push(label);
  return `if (!(${condition})) return ${checks.length};`;
}
const harness = `
typedef unsigned char u8;
typedef int int32_t;
int _fltused = 0;
${defines}
${types}
enum { Mec_Car, Mec_Car_V550, Omni_Car, Akm_Car, Diff_Car,
       FourWheel_Car, FourWheel_Car_V550, Tank_Car };
SEND_DATA Send_Data;
RECEIVE_DATA Receive_Data;
SEND_AutoCharge_DATA Send_AutoCharge_Data;
struct Motor { float Encoder; int32_t speed, position; } MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;
struct Axes { short x, y, z; };
struct { struct Axes accel, gyro; } imu;
int Car_Mode, Flag_Stop, start_position_flagLB, start_position_flagRA;
int32_t start_position_motorRA;
float Axle_spacing = 0.25f, Wheel_spacing = 0.25f;
float Omni_turn_radiaus = 0.25f, X_PARAMETER = 0.5f;
float Voltage, Charging_Current, ETS;
u8 RED_STATE, Charging, Allow_Recharge;
static unsigned math_calls;
static float fabsf(float x) { return x < 0 ? -x : x; }
static float sqrtf(float x) { ++math_calls; return x; }
static float atanf(float x) { ++math_calls; return x; }
static u8 tx[3][24];
static unsigned tx_len[3], tx_overflow;
static void record(unsigned port, u8 byte) {
    if (tx_len[port] < 24) tx[port][tx_len[port]++] = byte;
    else ++tx_overflow;
}
static void usart1_send(u8 byte) { record(0, byte); }
static void usart3_send(u8 byte) { record(1, byte); }
static void usart5_send(u8 byte) { record(2, byte); }
${extract('u8 Check_Sum(')}
${extract('u8 Check_Sum_AutoCharge(')}
${extract('void data_transition(')}
${extract('void USART1_SEND(')}
${extract('void USART3_SEND(')}
${extract('void USART5_SEND(')}
static int signed_be(unsigned offset) {
    unsigned value = ((unsigned)Send_Data.buffer[offset] << 8) | Send_Data.buffer[offset+1];
    return value >= 0x8000 ? (int)value - 65536 : (int)value;
}
static int valid_frame(void) {
    unsigned i;
    u8 sum = 0;
    for (i = 0; i < 22; ++i) sum ^= Send_Data.buffer[i];
    return Send_Data.buffer[0] == 0x7B && Send_Data.buffer[23] == 0x7D &&
           Send_Data.buffer[22] == sum;
}
int test(void) {
    unsigned i, p;
    Car_Mode = FourWheel_Car;
    data_transition();
    ${check('valid_frame()', 'cold boot with no steering positions still emits a valid 24-byte frame')}
    ${check('signed_be(2)==0 && signed_be(4)==0 && signed_be(6)==0 && Send_Data.buffer[22]==0x7B', 'stationary zero samples retain zero velocity and a nonzero framing checksum')}
    MOTOR_A.Encoder = MOTOR_B.Encoder = -0.25f;
    MOTOR_C.Encoder = MOTOR_D.Encoder = -0.125f;
    imu.accel.x = -512; imu.accel.y = 0x1234; imu.accel.z = -2000;
    imu.gyro.x = -1001; imu.gyro.y = 32767; imu.gyro.z = -321;
    Voltage = 12.5f;
    Charging_Current = -300;
    RED_STATE = 2; Charging = 1; Allow_Recharge = 1;
    data_transition();
    ${check('signed_be(2)==-187 && Send_Data.buffer[2]==0xFF && Send_Data.buffer[3]==0x45', 'four-wheel velocity is packed as signed big-endian int16 before steering initialization')}
    ${check('signed_be(4)==0 && signed_be(6)==250', 'four-wheel yaw and unsupported lateral velocity retain the existing kinematics')}
    ${check('signed_be(8)==0x1234 && signed_be(10)==512 && signed_be(12)==-2000', 'accelerometer ROS axis mapping and negative sample bytes')}
    ${check('signed_be(14)==32767 && signed_be(16)==1001 && signed_be(18)==-321', 'gyroscope axis mapping and signed big-endian values')}
    ${check('signed_be(20)==12500 && Send_Data.buffer[20]==0x30 && Send_Data.buffer[21]==0xD4', 'voltage converts volts to millivolts in the existing byte offsets')}
    ${check('valid_frame()', 'nonzero and negative sensor data are included in the frame XOR')}
    ${check('Send_AutoCharge_Data.buffer[0]==0x7C && Send_AutoCharge_Data.buffer[7]==0x7F', 'recharge frame is also framed before steering initialization')}
    ${check('Send_AutoCharge_Data.buffer[1]==0xFE && Send_AutoCharge_Data.buffer[2]==0xD4', 'negative charging current remains signed big-endian')}
    ${check('Send_AutoCharge_Data.buffer[3]==2 && Send_AutoCharge_Data.buffer[4]==1 && Send_AutoCharge_Data.buffer[5]==1', 'recharge status and enable byte retain their protocol offsets')}
    { u8 sum = 0; for(i=0;i<6;++i) sum ^= Send_AutoCharge_Data.buffer[i];
      ${check('Send_AutoCharge_Data.buffer[6]==sum', 'recharge XOR includes all six leading bytes')}
    }
    Flag_Stop = 1;
    data_transition();
    ${check('Send_Data.buffer[1]==1 && signed_be(18)==0', 'stop flag is transmitted and preserves legacy gyro-Z suppression')}
    ${check('signed_be(8)==0x1234 && signed_be(20)==12500 && valid_frame()', 'stop flag does not suppress IMU, voltage or complete frame generation')}
    Flag_Stop = 0;
    Car_Mode = Akm_Car;
    start_position_flagLB = 0; start_position_flagRA = 1;
    data_transition();
    ${check('signed_be(2)==0 && signed_be(4)==0 && signed_be(6)==0', 'Ackermann waits for the missing left initial position without reusing old velocity')}
    ${check('signed_be(8)==0x1234 && signed_be(18)==-321 && signed_be(20)==12500 && valid_frame()', 'Ackermann missing left position still publishes sensor data and framing')}
    start_position_flagLB = 1; start_position_flagRA = 0;
    Send_Data.Sensor_Str.X_speed = Send_Data.Sensor_Str.Z_speed = 999;
    data_transition();
    ${check('signed_be(2)==0 && signed_be(4)==0 && signed_be(6)==0 && valid_frame()', 'Ackermann also guards the missing right initial position')}
    start_position_flagLB = start_position_flagRA = 1;
    MOTOR_A.position = MOTOR_B.position = start_position_motorRA = 0;
    MOTOR_C.speed = 810; MOTOR_D.speed = -810;
    data_transition();
    ${check('signed_be(2)>156 && signed_be(2)<158 && signed_be(4)==0 && signed_be(6)==0', 'Ackermann straight-line telemetry resumes when both positions are ready')}
    ${check('valid_frame() && math_calls==0', 'tested Ackermann paths neither require mocked curved-turn math nor corrupt checksums')}
    Car_Mode = FourWheel_Car_V550;
    start_position_flagLB = start_position_flagRA = 0;
    data_transition();
    ${check('signed_be(2)==-187 && signed_be(6)==250 && valid_frame()', 'V550 four-wheel telemetry is independent of steering initialization too')}
    USART1_SEND(); USART3_SEND(); USART5_SEND();
    ${check('tx_len[0]==24 && tx_len[1]==24 && tx_len[2]==24 && tx_overflow==0', 'each UART sends exactly one 24-byte telemetry frame')}
    { int same=1; for(p=0;p<3;++p) for(i=0;i<24;++i) if(tx[p][i]!=Send_Data.buffer[i]) same=0;
      ${check('same', 'UART1, UART3 and UART5 preserve the same complete frame byte order')}
    }
    Car_Mode = 255;
    Send_Data.Sensor_Str.X_speed = 123; Send_Data.Sensor_Str.Y_speed = -456; Send_Data.Sensor_Str.Z_speed = 789;
    data_transition();
    ${check('signed_be(2)==0 && signed_be(4)==0 && signed_be(6)==0 && valid_frame()', 'unknown chassis mode cannot leak stale velocities but still sends a valid frame')}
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
  throw new Error(`Serial feedback regression failed: ${result.error ?? `case ${result.status}: ${checks[result.status - 1] ?? 'unknown failure'}`}`);
console.log(`PASS: ${checks.length} serial feedback checks against production C (cold boot, signed fields, IMU, recharge and three UART send loops).`);
