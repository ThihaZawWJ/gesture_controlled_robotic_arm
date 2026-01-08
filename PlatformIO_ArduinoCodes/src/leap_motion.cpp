#include "leap_motion.h"
#include <ctype.h>
#include <Arduino.h>

// const uint32_t BAUD = 115200;

// const uint16_t BUF_LEN   = 192;   // big enough for the whole CSV line
// const uint8_t  MAX_FIELDS = 32;   // max comma-separated tokens

// char    buf[BUF_LEN];
// uint8_t bi = 0;

// // Parsed values (update each frame if present)
// unsigned long t_ms = 0;
// float px=0, py=0, pz=0;
// float vx=0, vy=0, vz=0;
// float yaw=0, pitch=0, roll=0;
// float grab=0, pinch=0;
// int   extCount=0, fThumb=0, fIndex=0, fMiddle=0, fRing=0, fPinky=0;
// float ex=0, ey=0, ez=0, wx=0, wy=0, wz=0;

// void leapMotionSetup() {
//   Serial.begin(BAUD);
// }

// // Small helper: parse unsigned long safely from C-string
// bool parseUL(const char* s, unsigned long &out){
//   char* end=nullptr;
//   unsigned long v = strtoul(s, &end, 10);
//   if (end==s) return false; // no digits
//   out = v; return true;
// }

// void leapMotionUpdate() {
//   // read until newline
//   if (Serial.available()) {
//     char c = (char)Serial.read();
//     if (c == '\r')
//     if (c != '\n') {
//       if (bi < BUF_LEN - 1) buf[bi++] = c;
//       else bi = 0; // overflow, reset buffer
//     }

//     // newline: terminate string
//     buf[bi] = '\0';
//     bi = 0;

//     if (buf[0] == '\0')           // empty line
//     if (!(buf[0]=='H' && buf[1]==',')) {
//       // Not our packet; ignore (or handle other message types)
//     }

//     // --- Split by comma into tokens ---
//     const char* fields[MAX_FIELDS];
//     uint8_t nf = 0;
//     fields[nf++] = buf + 2; // start after "H,"

//     for (char* p = buf + 2; *p && nf < MAX_FIELDS; ++p) {
//       if (*p == ',') {
//         *p = '\0';
//         fields[nf++] = p + 1;
//       }
//     }

//     // Now fill variables by index if present.
//     // Index mapping (0-based from after "H,"):
//     //  0:t, 1:px, 2:py, 3:pz, 4:vx, 5:vy, 6:vz, 7:yaw, 8:pitch, 9:roll,
//     // 10:grab, 11:pinch, 12:extCount, 13:thumb, 14:index, 15:middle, 16:ring, 17:pinky,
//     // 18:ex, 19:ey, 20:ez, 21:wx, 22:wy, 23:wz

//     if (nf > 0)  parseUL(fields[0], t_ms);
//     if (nf > 1)  px      = atof(fields[1]);
//     if (nf > 2)  py      = atof(fields[2]);
//     if (nf > 3)  pz      = atof(fields[3]);
//     if (nf > 4)  vx      = atof(fields[4]);
//     if (nf > 5)  vy      = atof(fields[5]);
//     if (nf > 6)  vz      = atof(fields[6]);
//     if (nf > 7)  yaw     = atof(fields[7]);
//     if (nf > 8)  pitch   = atof(fields[8]);
//     if (nf > 9)  roll    = atof(fields[9]);
//     if (nf > 10) grab    = atof(fields[10]);
//     if (nf > 11) pinch   = atof(fields[11]);
//     if (nf > 12) extCount= atoi(fields[12]);
//     if (nf > 13) fThumb  = atoi(fields[13]);
//     if (nf > 14) fIndex  = atoi(fields[14]);
//     if (nf > 15) fMiddle = atoi(fields[15]);
//     if (nf > 16) fRing   = atoi(fields[16]);
//     if (nf > 17) fPinky  = atoi(fields[17]);
//     if (nf > 18) ex      = atof(fields[18]);
//     if (nf > 19) ey      = atof(fields[19]);
//     if (nf > 20) ez      = atof(fields[20]);
//     if (nf > 21) wx      = atof(fields[21]);
//     if (nf > 22) wy      = atof(fields[22]);
//     if (nf > 23) wz      = atof(fields[23]);

//     // --- Example use: simple LED gate on palm height (py) ---

//     // --- Optional debug: print a compact line (disable in production) ---
//     // Serial.print("py="); Serial.print(py, 1);
//     // Serial.print("  yaw="); Serial.print(yaw, 3);
//     // Serial.print("  grab="); Serial.print(grab, 2);
//     // Serial.print("  pinch="); Serial.print(pinch, 2);
//     // Serial.print("  ext="); Serial.print(extCount);
//     // Serial.print("  T/I/M/R/P="); Serial.print(fThumb); Serial.print('/');
//     // Serial.print(fIndex); Serial.print('/'); Serial.print(fMiddle); Serial.print('/');
//     // Serial.print(fRing); Serial.print('/'); Serial.println(fPinky);

//     if (py>200){
//       digitalWrite(13, HIGH);
//       // delay(500);
//       // digitalWrite(LED_PIN, LOW);
//       // delay(500);
//     }
//   }
// }