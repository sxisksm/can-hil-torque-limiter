#include <SPI.h>
#include <mcp2515.h>

const uint8_t CS_PIN = 5;
MCP2515 mcp2515(CS_PIN, 1000000);  // Keep 100000 if you lowered SPI clock earlier

// Torque limiter tuning (values in 0.1% / 0.1 km/h units)
const uint16_t MIN_REF_SPEED_X10 = 50;   // 5.0 km/h minimum speed for TC
const int32_t  SLIP_THRESH_X10   = 120;  // 12.0% slip starts torque cut
const int32_t  SLIP_BAND_X10     = 200;  // 20.0% ramp band (12% -> 32% slip)
const int32_t  MAX_CUT_PCT       = 80;   // Max 80% cut (20% torque floor)

struct can_frame rxMsg;
struct can_frame txMsg;

void setup() {
  Serial.begin(115200);
  SPI.begin(18, 19, 23, CS_PIN);

  MCP2515::ERROR r1 = mcp2515.reset();
  MCP2515::ERROR r2 = mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ);
  MCP2515::ERROR r3 = mcp2515.setNormalMode();

  Serial.print("ECU READY reset="); Serial.print(r1);
  Serial.print(" bitrate="); Serial.print(r2);
  Serial.print(" mode="); Serial.println(r3);
}

void loop() {
  if (mcp2515.readMessage(&rxMsg) != MCP2515::ERROR_OK) {
    return;
  }
  if (rxMsg.can_id != 0x100 || rxMsg.can_dlc < 6) {
    return;
  }

  uint16_t vFrontX10  = ((uint16_t)rxMsg.data[0] << 8) | rxMsg.data[1];
  uint16_t vRearX10   = ((uint16_t)rxMsg.data[2] << 8) | rxMsg.data[3];
  uint8_t  throttleIn = rxMsg.data[4];
  if (throttleIn > 100) throttleIn = 100;
  uint8_t  seq        = rxMsg.data[5];

  int32_t slipX10 = 0;
  uint8_t flags   = 0;
  uint8_t capPct  = 100;

  if (vFrontX10 < MIN_REF_SPEED_X10) {
    flags |= 0x02;  // Bit 1: low-speed inhibit
  } else {
    slipX10 = ((int32_t)vRearX10 - (int32_t)vFrontX10) * 1000 / (int32_t)vFrontX10;
    if (slipX10 > 1000)  slipX10 = 1000;
    if (slipX10 < -1000) slipX10 = -1000;

    if (slipX10 > SLIP_THRESH_X10) {
      int32_t excessX10 = slipX10 - SLIP_THRESH_X10;
      if (excessX10 > SLIP_BAND_X10) excessX10 = SLIP_BAND_X10;
      int32_t cutPct = (excessX10 * MAX_CUT_PCT) / SLIP_BAND_X10;
      capPct = (uint8_t)(100 - cutPct);
    }
  }

  uint8_t torqueOut = (throttleIn < capPct) ? throttleIn : capPct;
  if (torqueOut < throttleIn) {
    flags |= 0x01;  // Bit 0: TC active
  }

  uint16_t slipBits = (uint16_t)(int16_t)slipX10;
  txMsg.can_id  = 0x200;
  txMsg.can_dlc = 8;
  txMsg.data[0] = torqueOut;
  txMsg.data[1] = (uint8_t)((slipBits >> 8) & 0xFF);
  txMsg.data[2] = (uint8_t)(slipBits & 0xFF);
  txMsg.data[3] = flags;
  txMsg.data[4] = seq;
  txMsg.data[5] = 0;
  txMsg.data[6] = 0;
  txMsg.data[7] = 0;

  mcp2515.sendMessage(&txMsg);

  Serial.print("seq="); Serial.print(seq);
  Serial.print(" vf="); Serial.print(vFrontX10 / 10.0f, 1);
  Serial.print(" vr="); Serial.print(vRearX10 / 10.0f, 1);
  Serial.print(" slip="); Serial.print(slipX10 / 10.0f, 1);
  Serial.print("% req="); Serial.print(throttleIn);
  Serial.print("% -> out="); Serial.print(torqueOut);
  Serial.println((flags & 0x01) ? "% [TC CUT]" : "%");
}
