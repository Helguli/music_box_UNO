#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

// 256-sample 8-bit SIGNED sine wave lookup table (-127 to +127)
const int8_t sineTable[256] PROGMEM = {
     0,    3,    6,    9,   12,   15,   18,   21,   24,   27,   30,   34,   37,   39,   42,   45,
    48,   51,   54,   57,   60,   62,   65,   68,   70,   73,   75,   78,   80,   83,   85,   87,
    90,   92,   94,   96,   98,  100,  102,  104,  106,  107,  109,  110,  112,  113,  115,  116,
   117,  118,  120,  121,  122,  122,  123,  124,  125,  125,  126,  126,  126,  127,  127,  127,
   127,  127,  127,  127,  126,  126,  126,  125,  125,  124,  123,  122,  122,  121,  120,  118,
   117,  116,  115,  113,  112,  110,  109,  107,  106,  104,  102,  100,   98,   96,   94,   92,
    90,   87,   85,   83,   80,   78,   75,   73,   70,   68,   65,   62,   60,   57,   54,   51,
    48,   45,   42,   39,   37,   34,   30,   27,   24,   21,   18,   15,   12,    9,    6,    3,
     0,   -4,   -7,  -10,  -13,  -16,  -19,  -22,  -25,  -28,  -31,  -35,  -38,  -40,  -43,  -46,
   -49,  -52,  -55,  -58,  -61,  -63,  -66,  -69,  -71,  -74,  -76,  -79,  -81,  -84,  -86,  -88,
   -91,  -93,  -95,  -97,  -99, -101, -103, -105, -107, -108, -110, -111, -113, -114, -116, -117,
  -118, -119, -121, -122, -123, -123, -124, -125, -126, -126, -127, -127, -127, -127, -127, -127,
  -127, -127, -127, -127, -127, -127, -127, -126, -126, -125, -124, -123, -123, -122, -121, -119,
  -118, -117, -116, -114, -113, -111, -110, -108, -107, -105, -103, -101,  -99,  -97,  -95,  -93,
   -91,  -88,  -86,  -84,  -81,  -79,  -76,  -74,  -71,  -69,  -66,  -63,  -61,  -58,  -55,  -52,
   -49,  -46,  -43,  -40,  -38,  -35,  -31,  -28,  -25,  -22,  -19,  -16,  -13,  -10,   -7,   -4
};

// Precomputed 16-bit phase increments for MIDI notes 0..127 at 15,625 Hz sample rate
// (Doubled compared to 31.25 kHz so pitch remains exact)
const uint16_t midiIncTable[128] PROGMEM = {
     34,    36,    39,    41,    43,    46,    49,    51,    55,    58,    61,    65,
     69,    73,    77,    82,    87,    92,    97,   103,   109,   116,   122,   130,
    137,   146,   154,   163,   173,   183,   194,   206,   218,   231,   245,   259,
    275,   291,   309,   327,   346,   367,   389,   412,   436,   462,   490,   519,
    550,   583,   617,   654,   693,   734,   778,   824,   873,   925,   980,  1038,
   1100,  1165,  1235,  1308,  1386,  1468,  1556,  1648,  1746,  1850,  1960,  2077,
   2200,  2331,  2469,  2616,  2772,  2937,  3111,  3296,  3492,  3700,  3920,  4153,
   4400,  4662,  4939,  5233,  5544,  5873,  6223,  6593,  6985,  7400,  7840,  8306,
   8800,  9323,  9878, 10465, 11087, 11747, 12445, 13185, 13969, 14800, 15680, 16612,
  17600, 18647, 19755, 20930, 22175, 23493, 24890, 26370, 27938, 29599, 31360, 33224,
  35200, 37293, 39511, 41860, 44349, 46986, 49780, 52740
};

#include "song.h"

const uint8_t NUM_VOICES = 4;

// Non-volatile accumulators (only accessed inside ISR, so GCC keeps them in registers)
uint16_t phaseAcc[NUM_VOICES] = {0, 0, 0, 0};
uint16_t overtoneAcc[NUM_VOICES] = {0, 0, 0, 0};

// Shared between loop() and ISR (8-bit reads/writes are naturally atomic on AVR!)
volatile uint16_t phaseInc[NUM_VOICES] = {0, 0, 0, 0};
volatile uint16_t overtoneInc[NUM_VOICES] = {0, 0, 0, 0};
volatile uint8_t voiceAmp[NUM_VOICES] = {0, 0, 0, 0};      // 0..255
volatile uint8_t overtoneAmp[NUM_VOICES] = {0, 0, 0, 0};   // 0..255

// Envelope state managed in loop() at 1000 Hz (1 ms ticks)
uint16_t envLevel[NUM_VOICES] = {0, 0, 0, 0};
uint16_t otLevel[NUM_VOICES] = {0, 0, 0, 0};
bool isAttacking[NUM_VOICES] = {false, false, false, false};

const uint16_t ATTACK_STEP = 28000;     // ~2.3 ms attack
const uint16_t DECAY_MULT = 65150;      // ~1.2 s ring-out
const uint16_t OVERTONE_DECAY = 58000;  // ~20 ms metallic ping

uint8_t nextVoice = 0;
uint16_t songIndex = 0;
uint32_t lastStepMillis = 0;
uint32_t lastEnvMillis = 0;
bool isWaitingEndPause = false;

void pluckMidiNote(uint8_t midiNote) {
  if (midiNote > 127) return;
  uint16_t inc = pgm_read_word(&midiIncTable[midiNote]);

  // 2.75x metallic strike overtone (keep below 7.5 kHz Nyquist for 15.625 kHz rate)
  uint32_t otCalc = ((uint32_t)inc * 704) >> 8;
  uint16_t otInc = (otCalc > 31000) ? (inc << 1) : (uint16_t)otCalc;

  // Pick silent voice first, otherwise quietest decaying voice
  uint8_t bestVoice = nextVoice;
  uint16_t lowestLevel = 65535;
  for (uint8_t i = 0; i < NUM_VOICES; i++) {
    if (envLevel[i] == 0 && !isAttacking[i]) {
      bestVoice = i;
      break;
    }
    if (!isAttacking[i] && envLevel[i] < lowestLevel) {
      lowestLevel = envLevel[i];
      bestVoice = i;
    }
  }
  nextVoice = (bestVoice + 1) & 0x03;

  envLevel[bestVoice] = 0;
  otLevel[bestVoice] = 65535;
  isAttacking[bestVoice] = true;

  cli();
  phaseInc[bestVoice] = inc;
  overtoneInc[bestVoice] = otInc;
  voiceAmp[bestVoice] = 0;
  overtoneAmp[bestVoice] = 255;
  sei();
}

void setup() {
  pinMode(3, OUTPUT);

  cli();
  // Timer 2: 62.5 kHz 8-bit Fast PWM on Pin 3 (silent ultrasonic carrier)
  TCCR2A = _BV(COM2B1) | _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS20);
  OCR2B = 128;

  // Timer 1: 15,625 Hz CTC audio ISR (1,024 clock cycles per sample -> plenty of headroom!)
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS10);
  TCNT1 = 0;
  OCR1A = 1023;
  TIMSK1 = _BV(OCIE1A);
  sei();

  lastStepMillis = millis();
  lastEnvMillis = lastStepMillis;
}

// Ultra-lean ISR: Zero 32-bit math, zero loops, single-byte atomic amplitude reads
ISR(TIMER1_COMPA_vect) {
  int16_t mix = 0;
  uint8_t amp, otA;

  // Voice 0
  amp = voiceAmp[0];
  if (amp) {
    uint16_t p = phaseAcc[0] + phaseInc[0];
    phaseAcc[0] = p;
    int8_t w = (int8_t)pgm_read_byte(&sineTable[p >> 8]);
    mix += ((int16_t)w * amp) >> 8;

    otA = overtoneAmp[0];
    if (otA) {
      uint16_t op = overtoneAcc[0] + overtoneInc[0];
      overtoneAcc[0] = op;
      int8_t ow = (int8_t)pgm_read_byte(&sineTable[op >> 8]);
      mix += ((int16_t)ow * otA) >> 11;
    }
  }

  // Voice 1
  amp = voiceAmp[1];
  if (amp) {
    uint16_t p = phaseAcc[1] + phaseInc[1];
    phaseAcc[1] = p;
    int8_t w = (int8_t)pgm_read_byte(&sineTable[p >> 8]);
    mix += ((int16_t)w * amp) >> 8;

    otA = overtoneAmp[1];
    if (otA) {
      uint16_t op = overtoneAcc[1] + overtoneInc[1];
      overtoneAcc[1] = op;
      int8_t ow = (int8_t)pgm_read_byte(&sineTable[op >> 8]);
      mix += ((int16_t)ow * otA) >> 11;
    }
  }

  // Voice 2
  amp = voiceAmp[2];
  if (amp) {
    uint16_t p = phaseAcc[2] + phaseInc[2];
    phaseAcc[2] = p;
    int8_t w = (int8_t)pgm_read_byte(&sineTable[p >> 8]);
    mix += ((int16_t)w * amp) >> 8;

    otA = overtoneAmp[2];
    if (otA) {
      uint16_t op = overtoneAcc[2] + overtoneInc[2];
      overtoneAcc[2] = op;
      int8_t ow = (int8_t)pgm_read_byte(&sineTable[op >> 8]);
      mix += ((int16_t)ow * otA) >> 11;
    }
  }

  // Voice 3
  amp = voiceAmp[3];
  if (amp) {
    uint16_t p = phaseAcc[3] + phaseInc[3];
    phaseAcc[3] = p;
    int8_t w = (int8_t)pgm_read_byte(&sineTable[p >> 8]);
    mix += ((int16_t)w * amp) >> 8;

    otA = overtoneAmp[3];
    if (otA) {
      uint16_t op = overtoneAcc[3] + overtoneInc[3];
      overtoneAcc[3] = op;
      int8_t ow = (int8_t)pgm_read_byte(&sineTable[op >> 8]);
      mix += ((int16_t)ow * otA) >> 11;
    }
  }

  // Divide by 4 and convert signed (-127..127) to PWM duty cycle (0..255)
  OCR2B = (uint8_t)((mix >> 2) + 128);
}

void updateEnvelopes() {
  for (uint8_t v = 0; v < NUM_VOICES; v++) {
    if (isAttacking[v]) {
      uint32_t nextLvl = (uint32_t)envLevel[v] + ATTACK_STEP;
      if (nextLvl >= 65535) {
        envLevel[v] = 65535;
        isAttacking[v] = false;
      } else {
        envLevel[v] = (uint16_t)nextLvl;
      }
      voiceAmp[v] = envLevel[v] >> 8; // Single-byte atomic write
    } else if (envLevel[v] > 0) {
      envLevel[v] = ((uint32_t)envLevel[v] * DECAY_MULT) >> 16;
      if (envLevel[v] < 256) envLevel[v] = 0;
      voiceAmp[v] = envLevel[v] >> 8;
    }

    if (otLevel[v] > 0) {
      otLevel[v] = ((uint32_t)otLevel[v] * OVERTONE_DECAY) >> 16;
      if (otLevel[v] < 256) otLevel[v] = 0;
      overtoneAmp[v] = otLevel[v] >> 8;
    }
  }
}

void loop() {
  uint32_t now = millis();

  // 1. Update envelopes every 1 ms outside the ISR
  if (now - lastEnvMillis >= 1) {
    lastEnvMillis = now;
    updateEnvelopes();
  }

  // 2. Step through song events
  if (isWaitingEndPause) {
    if (now - lastStepMillis >= 1500) {
      isWaitingEndPause = false;
      songIndex = 0;
      lastStepMillis = now;
    }
    return;
  }

  uint16_t packed = pgm_read_word(&songData[songIndex]);
  uint16_t deltaMs = (packed >> 7) << 2;
  uint8_t note = packed & 0x7F;

  if (now - lastStepMillis >= deltaMs) {
    lastStepMillis += deltaMs;

    if (note == 127) {
      isWaitingEndPause = true;
      lastStepMillis = now;
    } else {
      pluckMidiNote(note);
      songIndex++;
    }
  }
}

