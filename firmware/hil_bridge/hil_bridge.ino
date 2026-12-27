#include <SPI.h>
#include <mcp2515.h>

const uint8_t CS_PIN = 5;
MCP2515 mcp2515(CS_PIN, 1000000);  // Change to 100000 if COM9 needed 100 kHz earlier

struct can_frame txMsg;
struct can_frame rxMsg;
char lineBuf[64];
uint8_t linePos = 0;

void handleSerialLine(char *line) {
  char *p = line;
  float vf = strtof(p, &p); if (*p != ',') return;
  float vr = strtof(p + 1, &p); if (*p != ',') return;
  long thr = strtol(p + 1, &p, 10); if (*p != ',') return;
  long seq = strtol(p + 1, &p, 10);

  long vfX10 = (long)(vf * 10.0f + 0.5f);
  long vrX10 = (long)(vr * 10.0f + 0.5f);
  if (vfX10 < 0) vfX10 = 0; if (vfX10 > 65535) vfX10 = 65535;
  if (vrX10 < 0) vrX10 = 0; if (vrX10 > 65535) vrX10 = 65535;
  if (thr < 0) thr = 0; if (thr > 100) thr = 100;

  txMsg.can_id  = 0x100;
  txMsg.can_dlc = 8;
  txMsg.data[0] = (uint8_t)((vfX10 >> 8) & 0xFF);
  txMsg.data[1] = (uint8_t)(vfX10 & 0xFF);
  txMsg.data[2] = (uint8_t)((vrX10 >> 8) & 0xFF);
  txMsg.data[3] = (uint8_t)(vrX10 & 0xFF);
  txMsg.data[4] = (uint8_t)thr;
  txMsg.data[5] = (uint8_t)(seq & 0xFF);
  txMsg.data[6] = 0;
  txMsg.data[7] = 0;

  mcp2515.sendMessage(&txMsg);
}

void setup() {
  Serial.begin(115200);
  SPI.begin(18, 19, 23, CS_PIN);

  MCP2515::ERROR r1 = mcp2515.reset();
  MCP2515::ERROR r2 = mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ);
  MCP2515::ERROR r3 = mcp2515.setNormalMode();

  Serial.print("BRIDGE READY reset="); Serial.print(r1);
  Serial.print(" bitrate="); Serial.print(r2);
  Serial.print(" mode="); Serial.println(r3);
}

void loop() {
  // PC USB -> CAN 0x100
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[linePos] = '\0';
      if (linePos > 0) handleSerialLine(lineBuf);
      linePos = 0;
    } else if (linePos < sizeof(lineBuf) - 1) {
      lineBuf[linePos++] = c;
    }
  }

  // CAN 0x200 -> PC USB
  if (mcp2515.readMessage(&rxMsg) == MCP2515::ERROR_OK) {
    if (rxMsg.can_id == 0x200 && rxMsg.can_dlc >= 5) {
      uint8_t torqueOut = rxMsg.data[0];
      int16_t slipX10   = (int16_t)(((uint16_t)rxMsg.data[1] << 8) | rxMsg.data[2]);
      uint8_t flags     = rxMsg.data[3];
      uint8_t seqEcho   = rxMsg.data[4];
      uint8_t eflg      = mcp2515.getErrorFlags();

      Serial.print("R,");
      Serial.print(seqEcho); Serial.print(",");
      Serial.print(torqueOut); Serial.print(",");
      Serial.print(slipX10 / 10.0f, 1); Serial.print(",");
      Serial.print(flags); Serial.print(",");
      Serial.println(eflg);
    }
  }
}
