/*
 * lab_10.ino — JESIDI-FM Synth completo (ESP32-S3 + PCM5102A)
 *
 * 5 capas: Carrier + Quinta + Pads + Earth + Choir + Acordes FM + Melodia
 * Core 1: audio I2S (prioridad 10)
 * Core 0: WiFi AP + WebServer + DNS captive portal
 *
 * Conexiones:
 *   ESP32-S3        PCM5102A
 *   GPIO 14 ------  SCK  (MCLK)
 *   GPIO 13 ------  BCK  (BCLK)
 *   GPIO 12 ------  DIN  (DATA)
 *   GPIO 11 ------  LCK  (LRCLK)
 *   5V      ------  VCC
 *   GND     ------  GND
 *
 * Web UI: WiFi "JESIDI-FM" -> 192.168.4.1
 */

#include <driver/i2s.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>

// --- I2S pins ---
#define I2S_MCLK  14
#define I2S_BCK   13
#define I2S_DOUT  12
#define I2S_LCK   11

#define SAMPLE_RATE   22050
#define DMA_BUF_COUNT    16
#define DMA_BUF_LEN     256
#define TABLE_SIZE     2048

// --- Wavetables ---
float sinTable[TABLE_SIZE];
float triTable[TABLE_SIZE];

// ============================================
// RECIPES
// ============================================
#define R_CONSONANTE 0
#define R_QUINTAS    1
#define R_SEPTIMAL   2
#define R_GAMELAN    3
#define R_OM         4
#define R_OCEANO     5
#define R_AURORA     6
#define R_CUENCO     7
#define RECIPE_COUNT 8
#define EARTH_COUNT  10
#define CHOIR_COUNT  8

// [recipe][osc][ratio, gain, tri] — gains boosted (x2 vs original)
const float EARTH_RECIPES[RECIPE_COUNT][EARTH_COUNT][3] = {
  // consonante
  {{1.0f,0.12f,1},{1.003f,0.10f,1},{1.25f,0.08f,0},{1.253f,0.07f,0},{1.5f,0.09f,1},{1.504f,0.08f,1},{1.667f,0.06f,0},{1.670f,0.05f,0},{2.0f,0.05f,0},{2.005f,0.04f,0}},
  // quintas
  {{1.0f,0.12f,0},{1.002f,0.10f,0},{1.5f,0.11f,0},{1.504f,0.09f,0},{2.25f,0.08f,0},{2.256f,0.07f,0},{3.0f,0.06f,0},{3.008f,0.05f,0},{4.5f,0.04f,0},{4.51f,0.03f,0}},
  // septimal
  {{1.0f,0.14f,1},{1.003f,0.12f,1},{1.167f,0.09f,0},{1.170f,0.08f,0},{1.4f,0.10f,0},{1.404f,0.08f,0},{1.75f,0.11f,0},{1.754f,0.09f,0},{2.0f,0.06f,0},{2.005f,0.05f,0}},
  // gamelan
  {{1.0f,0.12f,0},{1.004f,0.10f,0},{2.76f,0.10f,0},{2.77f,0.08f,0},{5.404f,0.08f,0},{5.42f,0.06f,0},{8.933f,0.06f,0},{8.96f,0.04f,0},{1.588f,0.07f,0},{1.592f,0.06f,0}},
  // om
  {{1.0f,0.14f,1},{1.002f,0.12f,1},{1.5f,0.09f,0},{1.503f,0.08f,0},{2.0f,0.10f,0},{2.004f,0.09f,0},{3.0f,0.07f,0},{3.006f,0.06f,0},{2.667f,0.05f,0},{2.672f,0.04f,0}},
  // oceano
  {{1.0f,0.16f,1},{1.001f,0.14f,1},{0.5f,0.12f,1},{0.501f,0.10f,1},{1.5f,0.06f,0},{1.502f,0.05f,0},{0.75f,0.08f,1},{0.751f,0.07f,1},{2.0f,0.04f,0},{2.002f,0.03f,0}},
  // aurora
  {{1.0f,0.10f,0},{1.003f,0.08f,0},{1.25f,0.10f,0},{1.254f,0.09f,0},{1.667f,0.10f,0},{1.671f,0.09f,0},{2.5f,0.08f,0},{2.506f,0.07f,0},{3.333f,0.06f,0},{3.34f,0.05f,0}},
  // cuenco
  {{1.0f,0.14f,0},{1.003f,0.12f,0},{1.659f,0.07f,0},{1.665f,0.06f,0},{2.0f,0.10f,0},{2.005f,0.08f,0},{4.007f,0.07f,0},{4.015f,0.06f,0},{5.356f,0.05f,0},{5.365f,0.04f,0}}
};

// [recipe][osc][ratio, gain]
const float CHOIR_RECIPES[RECIPE_COUNT][CHOIR_COUNT][2] = {
  {{2.0f,0.07f},{2.01f,0.065f},{3.0f,0.05f},{3.015f,0.045f},{4.0f,0.04f},{4.02f,0.035f},{5.0f,0.03f},{6.0f,0.025f}},
  {{3.0f,0.06f},{3.01f,0.055f},{4.5f,0.05f},{4.52f,0.04f},{6.0f,0.035f},{6.02f,0.03f},{9.0f,0.02f},{9.03f,0.015f}},
  {{1.75f,0.07f},{1.76f,0.06f},{3.5f,0.05f},{3.52f,0.04f},{2.333f,0.04f},{2.34f,0.035f},{4.667f,0.03f},{7.0f,0.02f}},
  {{2.76f,0.06f},{2.78f,0.05f},{5.4f,0.04f},{5.44f,0.035f},{1.588f,0.04f},{1.595f,0.035f},{8.93f,0.02f},{4.2f,0.025f}},
  {{2.0f,0.06f},{2.005f,0.055f},{3.0f,0.05f},{3.01f,0.045f},{4.0f,0.04f},{4.015f,0.035f},{5.333f,0.03f},{6.0f,0.025f}},
  {{1.5f,0.05f},{1.503f,0.045f},{2.0f,0.04f},{2.003f,0.035f},{0.75f,0.04f},{0.752f,0.035f},{3.0f,0.025f},{3.005f,0.02f}},
  {{2.5f,0.06f},{2.51f,0.055f},{3.333f,0.05f},{3.345f,0.045f},{5.0f,0.04f},{5.015f,0.035f},{6.667f,0.03f},{8.333f,0.02f}},
  {{4.007f,0.06f},{4.02f,0.05f},{5.356f,0.04f},{5.37f,0.035f},{10.71f,0.03f},{10.75f,0.025f},{8.02f,0.025f},{1.891f,0.03f}}
};

// Carrier ratios per recipe [recipe][3 voices]
const float CARRIER_RATIOS[RECIPE_COUNT][3] = {
  {1.0f, 1.0f, 1.0f},       // consonante
  {1.0f, 1.5f, 2.0f},       // quintas
  {1.0f, 1.75f, 1.0f},      // septimal
  {1.0f, 2.76f, 1.588f},    // gamelan
  {1.0f, 1.5f, 2.0f},       // om
  {1.0f, 0.5f, 0.75f},      // oceano
  {1.0f, 1.25f, 1.667f},    // aurora
  {1.0f, 1.659f, 2.0f}      // cuenco
};

// ============================================
// CHORD PROGRESSIONS (just intonation)
// ============================================
#define PROG_NONE   0
#define PROG_MAJOR  1
#define PROG_MINOR  2
#define PROG_SACRED 3
#define PROG_DREAM  4
#define PROG_COUNT  5
#define CHORDS_PER_PROG 4

const float PROGS[PROG_COUNT][CHORDS_PER_PROG][3] = {
  {{0,0,0},{0,0,0},{0,0,0},{0,0,0}}, // none
  {{1.0f,1.25f,1.5f},{1.333f,1.667f,2.0f},{1.0f,1.25f,1.5f},{1.5f,1.875f,2.25f}}, // major I-IV-I-V
  {{1.0f,1.2f,1.5f},{1.333f,1.6f,2.0f},{1.0f,1.2f,1.5f},{1.5f,1.8f,2.25f}},       // minor
  {{1.0f,1.5f,2.0f},{1.333f,2.0f,2.667f},{1.0f,1.5f,2.0f},{1.5f,2.25f,3.0f}},     // sacred
  {{1.0f,1.25f,1.5f},{1.0f,1.2f,1.6f},{1.333f,1.667f,2.0f},{1.0f,1.25f,1.5f}}      // dream
};

// ============================================
// MELODY SCALES (just intonation, 5 notes per octave)
// ============================================
#define SCALE_PENTA    0
#define SCALE_PURA     1
#define SCALE_LUMINOSA 2
#define SCALE_PROFUNDA 3
#define SCALE_QUINTAS  4
#define MSCALE_COUNT   5
#define NOTES_PER_OCT  5
#define MEL_SCALE_LEN  10  // 5 * 2 octaves

const float MEL_SCALE_DEFS[MSCALE_COUNT][NOTES_PER_OCT] = {
  {1.0f, 1.125f, 1.25f, 1.5f, 1.667f},   // Pentatonica (9/8, 5/4, 3/2, 5/3)
  {1.0f, 1.25f, 1.333f, 1.5f, 2.0f},      // Pura (5/4, 4/3, 3/2, 2)
  {1.0f, 1.125f, 1.5f, 1.667f, 2.0f},     // Luminosa
  {1.0f, 1.333f, 1.5f, 1.667f, 2.0f},     // Profunda
  {1.0f, 1.5f, 2.0f, 3.0f, 4.0f}          // Quintas
};

// ============================================
// MELODY CELL PRESETS
// ============================================
#define STYLE_CONTEMP  0
#define STYLE_CAMPANA  1
#define STYLE_NARRAT   2
#define STYLE_ONDUL    3
#define STYLE_ESPACIAL 4
#define MSTYLE_COUNT   5
#define MAX_CELL_LEN   6
#define MAX_CELLS      9

const int8_t CELL_DATA[MSTYLE_COUNT][MAX_CELLS][MAX_CELL_LEN] = {
  // contemplativo
  {{0,1,2,1,0,0},{0,2,1,0,0,0},{2,1,0,0,0,0},{0,1,0,0,0,0},{0,3,2,0,0,0},{3,2,1,0,0,0},{0,1,2,3,0,0},{0,2,0,0,0,0},{3,0,0,0,0,0}},
  // campana
  {{0,0,0,0,0,0},{0,0,0,0,0,0},{0,2,0,0,0,0},{0,3,0,0,0,0},{2,0,0,0,0,0},{3,0,0,0,0,0},{0,1,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0}},
  // narrativo
  {{0,1,2,3,4,0},{4,3,2,1,0,0},{0,2,4,3,1,0},{0,1,3,4,3,1},{0,1,2,1,0,0},{4,2,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0}},
  // ondulante
  {{0,1,0,1,0,0},{0,2,0,2,0,0},{1,0,1,0,1,0},{0,1,2,1,0,0},{0,2,1,2,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0}},
  // espacial
  {{0,4,0,0,0,0},{4,0,0,0,0,0},{0,3,0,0,0,0},{0,4,2,0,0,0},{5,3,0,0,0,0},{0,2,5,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0}}
};

const uint8_t CELL_LENS[MSTYLE_COUNT][MAX_CELLS] = {
  {4,4,3,3,3,4,4,2,2},  // contemplativo
  {1,2,2,2,2,2,2,0,0},  // campana (7 cells)
  {5,5,5,6,5,3,0,0,0},  // narrativo (6 cells)
  {4,4,5,4,4,0,0,0,0},  // ondulante (5 cells)
  {2,2,2,3,3,3,0,0,0}   // espacial (6 cells)
};

const uint8_t CELL_COUNTS[MSTYLE_COUNT] = {9, 7, 6, 5, 6};

// ============================================
// PRESETS
// ============================================
#define PRESET_COUNT 14

struct PresetDef {
  float hz;
  float carrier, fifth, pad, earth, choir;
  float wrm, cdet, edet, cspread;
  float vib, drift, am;
  float chordVol, fmDepth, chordSpeed;
  float melVol, melSpeed, melFM;
  uint8_t recipe, prog, melStyle, melScale;
};

const PresetDef PRESET_DEFS[PRESET_COUNT] = {
  //         hz    car  5th  pad  ear  cho   wrm cdt edt csp   vib dft  am   cvol fmd  csp  mvol msp  mfm  rec          prg          sty             scl
  {136.1f, 0.30f,0.15f,0.12f,0.80f,0.00f, 0.85f,5,0.30f,8,  0.30f,1.0f,0.40f, 0,0.10f,14, 0,5,0.15f, R_CONSONANTE,PROG_MAJOR, STYLE_CONTEMP, SCALE_PENTA},    // 0 drone
  {220.0f, 0.08f,0.06f,0.10f,0.35f,0.70f, 0.72f,3,0.25f,12, 0.55f,0.8f,0.50f, 0,0.08f,14, 0,6,0.08f, R_CONSONANTE,PROG_DREAM, STYLE_ONDUL,   SCALE_LUMINOSA}, // 1 voces
  {136.1f, 0.20f,0.08f,0.15f,0.60f,0.45f, 0.80f,4,0.15f,6,  0.35f,0.5f,0.35f, 0,0.06f,16, 0,7,0.06f, R_OM,        PROG_SACRED,STYLE_CAMPANA, SCALE_QUINTAS},  // 2 om
  {65.41f, 0.25f,0.25f,0.08f,0.75f,0.30f, 0.78f,3,0.20f,4,  0.15f,0.3f,0.25f, 0,0.15f,20, 0,8,0.12f, R_QUINTAS,   PROG_SACRED,STYLE_NARRAT,  SCALE_QUINTAS},  // 3 catedral
  {292.0f, 0.10f,0.00f,0.05f,0.85f,0.40f, 0.55f,8,0.50f,15, 0.20f,1.5f,0.60f, 0,0.25f,10, 0,4,0.30f, R_GAMELAN,   PROG_MAJOR, STYLE_CAMPANA, SCALE_LUMINOSA}, // 4 gamelan
  {110.0f, 0.35f,0.00f,0.10f,0.75f,0.20f, 0.88f,4,0.35f,10, 0.40f,1.2f,0.55f, 0,0.12f,16, 0,6,0.15f, R_SEPTIMAL,  PROG_MINOR, STYLE_NARRAT,  SCALE_PROFUNDA}, // 5 septimal
  {55.0f,  0.35f,0.05f,0.20f,0.90f,0.10f, 0.93f,2,0.08f,3,  0.10f,0.15f,0.20f,0,0.06f,30, 0,10,0.06f,R_OCEANO,    PROG_MAJOR, STYLE_ESPACIAL,SCALE_PROFUNDA}, // 6 oceano
  {432.0f, 0.15f,0.20f,0.08f,0.50f,0.25f, 0.60f,7,0.30f,5,  0.15f,0.6f,0.30f, 0,0.10f,12, 0,5,0.10f, R_CONSONANTE,PROG_DREAM, STYLE_CONTEMP, SCALE_PURA},     // 7 cristal
  {36.71f, 0.40f,0.05f,0.15f,0.95f,0.15f, 0.95f,2,0.10f,4,  0.40f,0.4f,0.65f, 0,0.20f,24, 0,12,0.20f,R_SEPTIMAL,  PROG_MINOR, STYLE_ESPACIAL,SCALE_PROFUNDA}, // 8 abismo
  {330.0f, 0.12f,0.18f,0.10f,0.65f,0.50f, 0.65f,6,0.35f,9,  0.25f,0.9f,0.35f, 0,0.10f,12, 0,4,0.10f, R_AURORA,    PROG_MAJOR, STYLE_ONDUL,   SCALE_LUMINOSA}, // 9 aurora
  {54.0f,  0.15f,0.00f,0.08f,0.80f,0.35f, 0.82f,3,0.20f,5,  0.45f,0.7f,0.50f, 0,0.12f,18, 0,7,0.12f, R_CUENCO,    PROG_DREAM, STYLE_CAMPANA, SCALE_PURA},     // 10 cuenco
  {220.0f, 0.05f,0.00f,0.08f,0.25f,0.10f, 0.70f,3,0.20f,6,  0.25f,0.5f,0.30f, 0.65f,0.12f,12, 0.30f,5,0.12f, R_CONSONANTE,PROG_MAJOR,STYLE_CONTEMP,SCALE_PENTA},  // 11 acordes
  {136.1f, 0.10f,0.05f,0.10f,0.45f,0.25f, 0.80f,4,0.15f,6,  0.35f,0.4f,0.30f, 0.50f,0.08f,16, 0.25f,7,0.06f, R_OM,PROG_SACRED,STYLE_CAMPANA,SCALE_QUINTAS},   // 12 mantra
  {65.41f, 0.20f,0.10f,0.05f,0.55f,0.15f, 0.88f,3,0.20f,4,  0.15f,0.3f,0.25f, 0.45f,0.18f,20, 0.20f,8,0.18f, R_QUINTAS,PROG_MINOR,STYLE_NARRAT,SCALE_PROFUNDA} // 13 procesion
};

// ============================================
// LIVE PARAMETERS
// ============================================
volatile float masterVol     = 0.75f;
volatile float baseHz        = 136.1f;
volatile float carrierVol    = 0.30f;
volatile float fifthVol      = 0.15f;
volatile float padVol        = 0.12f;
volatile float earthVol      = 0.80f;
volatile float choirVol      = 0.00f;
volatile float warmth        = 0.85f;
volatile float carrierDetune = 5.0f;
volatile float earthDetune   = 0.30f;
volatile float choirSpread   = 8.0f;
volatile float vibratoDepth  = 0.30f;
volatile float driftScale    = 1.0f;
volatile float amDepth       = 0.40f;
volatile float chordVol      = 0.00f;
volatile float fmDepth       = 0.10f;
volatile float chordSpeed    = 14.0f;
volatile float melodyVol     = 0.00f;
volatile float melodySpeed   = 5.0f;
volatile float melodyFM      = 0.15f;
volatile float melSustain    = 0.50f;
volatile int   currentPreset = 0;
volatile uint8_t currentProg   = PROG_MAJOR;
volatile uint8_t currentMelStyle = STYLE_CONTEMP;
volatile uint8_t currentMelScale = SCALE_PENTA;
volatile float binauralBeat  = 0.0f;   // Hz diferencia (0=off)
volatile float binauralVol   = 0.0f;
volatile int   currentUserSlot = -1;  // -1 = factory, 0-7 = user slot
volatile bool  needsRecalc   = false;
#define USER_SLOTS 8

// --- Active recipe ---
uint8_t activeRecipe = R_CONSONANTE;
float earthRatio[EARTH_COUNT], earthGainArr[EARTH_COUNT];
uint8_t earthTri[EARTH_COUNT];
float earthDriftRate[EARTH_COUNT], earthDriftAmt[EARTH_COUNT];
float choirRatioArr[CHOIR_COUNT], choirGainArr[CHOIR_COUNT];
float activeCarrierRatio[3];

// --- Synthesis state ---
float carrierFreq[3], padFreq[2], earthFreq[EARTH_COUNT];
float choirFreq[CHOIR_COUNT], choirVibRate[CHOIR_COUNT];
float fifthFreq = 0;

float carrierPhase[3] = {0};
float fifthPhase = 0;
float padPhase[2] = {0};
float earthPhase[EARTH_COUNT] = {0};
float earthDriftPh[EARTH_COUNT] = {0};
float earthAmPh[EARTH_COUNT] = {0};
float choirPhase[CHOIR_COUNT] = {0};
float choirVibPh[CHOIR_COUNT] = {0};
float choirAmPh[CHOIR_COUNT] = {0};
float lpState = 0, lpAlpha = 0;

// --- Chord FM state ---
float chordCarrPh[3] = {0}, chordModPh[3] = {0}, chordAmPh[3] = {0};
float chordCurrentFreq[3] = {220,275,330};
float chordTargetFreq[3] = {220,275,330};
uint32_t chordSampleCount = 0;
uint8_t chordIdx = 0;
float chordGlideAlpha = 0;
const float CHORD_GAINS[3] = {0.35f, 0.28f, 0.22f};

// --- Melody state ---
float melCarrPh = 0, melModPh = 0, melVibPh = 0;
float melFreq = 0, melTargetFreq = 0;
uint32_t melSampleCount = 0;
float melEnvLevel = 0;
float melScale[MEL_SCALE_LEN];
float melGlideAlpha = 0;
float melDecayRate = 0.99995f;  // precomputed, updated when melodySpeed changes

// --- Binaural ---
float binPhaseL = 0, binPhaseR = 0;

// Melody composer
struct {
  float motif[MAX_CELL_LEN];
  int8_t cell[MAX_CELL_LEN];
  uint8_t cellLen;
  uint8_t motifLen;
  uint8_t motifAge;
  bool inPhrase;
  float phraseNotes[MAX_CELL_LEN];
  uint8_t phraseLen;
  uint8_t phraseIdx;
  uint8_t silenceLeft;
  uint8_t lastDeg;
} melMem;

// ============================================
// TABLE BUILD + LOOKUP
// ============================================
void buildTables() {
  for (int i = 0; i < TABLE_SIZE; i++) {
    float p = (float)i / TABLE_SIZE;
    sinTable[i] = sinf(p * 2.0f * M_PI);
    if (p < 0.25f)      triTable[i] = p * 4.0f;
    else if (p < 0.75f) triTable[i] = 2.0f - p * 4.0f;
    else                triTable[i] = p * 4.0f - 4.0f;
  }
}

inline float lkS(float phase) {
  float idx = phase * TABLE_SIZE;
  int i0 = (int)idx; float frac = idx - i0;
  i0 &= (TABLE_SIZE - 1);
  int i1 = (i0 + 1) & (TABLE_SIZE - 1);
  return sinTable[i0] + frac * (sinTable[i1] - sinTable[i0]);
}

inline float lkT(float phase) {
  float idx = phase * TABLE_SIZE;
  int i0 = (int)idx; float frac = idx - i0;
  i0 &= (TABLE_SIZE - 1);
  int i1 = (i0 + 1) & (TABLE_SIZE - 1);
  return triTable[i0] + frac * (triTable[i1] - triTable[i0]);
}

// Fast soft limiter — smooth saturation instead of hard clip
inline float softClip(float x) {
  if (x > 3.0f) return 1.0f;
  if (x < -3.0f) return -1.0f;
  float x2 = x * x;
  return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

inline float adv(float phase, float freq) {
  phase += freq / (float)SAMPLE_RATE;
  if (phase >= 1.0f) phase -= 1.0f;
  if (phase < 0.0f)  phase += 1.0f;
  return phase;
}

// ============================================
// RECIPE + PRESET + MELODY SCALE
// ============================================
void loadRecipe(uint8_t idx) {
  if (idx >= RECIPE_COUNT) idx = 0;
  activeRecipe = idx;
  for (int i = 0; i < EARTH_COUNT; i++) {
    earthRatio[i]     = EARTH_RECIPES[idx][i][0];
    earthGainArr[i]   = EARTH_RECIPES[idx][i][1];
    earthTri[i]       = (uint8_t)EARTH_RECIPES[idx][i][2];
    earthDriftRate[i]  = (i % 2 == 1) ? (0.005f + i * 0.001f) : 0;
    earthDriftAmt[i]   = (i % 2 == 1) ? (2.0f + i * 0.3f) : 0;
  }
  for (int i = 0; i < CHOIR_COUNT; i++) {
    choirRatioArr[i] = CHOIR_RECIPES[idx][i][0];
    choirGainArr[i]  = CHOIR_RECIPES[idx][i][1];
  }
  activeCarrierRatio[0] = CARRIER_RATIOS[idx][0];
  activeCarrierRatio[1] = CARRIER_RATIOS[idx][1];
  activeCarrierRatio[2] = CARRIER_RATIOS[idx][2];
}

float melSustainFloor = 0.125f;

void updateMelDecay() {
  float dk = -4.6f + melSustain * 4.1f; // 0=bell(-4.6) 1=singing(-0.5)
  melDecayRate = expf(dk / (melodySpeed * SAMPLE_RATE * 0.8f));
  melSustainFloor = melSustain * 0.25f;
}

void buildMelodyScale() {
  const float* base = MEL_SCALE_DEFS[currentMelScale];
  for (int i = 0; i < NOTES_PER_OCT; i++) {
    melScale[i] = base[i];
    melScale[i + NOTES_PER_OCT] = base[i] * 2.0f;
  }
  melMem.lastDeg = MEL_SCALE_LEN / 3;
  melTargetFreq = baseHz * melScale[melMem.lastDeg];
  melFreq = melTargetFreq;
  melGlideAlpha = 1.0f - expf(-4.0f / (0.03f * SAMPLE_RATE));
  melMem.motifLen = 0; melMem.cellLen = 0; melMem.motifAge = 0;
  melMem.inPhrase = false; melMem.phraseLen = 0;
  melMem.phraseIdx = 0; melMem.silenceLeft = 0;
  updateMelDecay();
}

void loadProgression() {
  chordIdx = 0;
  chordSampleCount = 0;
  if (currentProg > 0 && currentProg < PROG_COUNT) {
    for (int i = 0; i < 3; i++) {
      chordTargetFreq[i] = baseHz * PROGS[currentProg][0][i];
      chordCurrentFreq[i] = chordTargetFreq[i];
    }
  }
  chordGlideAlpha = 1.0f - expf(-4.0f / (2.0f * SAMPLE_RATE));
}

// --- Custom preset storage ---
struct SavedPreset {
  float hz, carrier, fifth, pad, earth, choir;
  float wrm, cdet, edet, cspread, vib, drift, am;
  float cvol, fmd, cspd;
  float mvol, mspd, mfm, msus;
  float bvol, bbeat;
  uint8_t recipe, prog, melStyle, melScale;
  uint8_t marker; // 0xAA = valid
};

void applyFactory(int idx) {
  const PresetDef& p = PRESET_DEFS[idx];
  baseHz = p.hz; carrierVol = p.carrier; fifthVol = p.fifth;
  padVol = p.pad; earthVol = p.earth; choirVol = p.choir;
  warmth = p.wrm; carrierDetune = p.cdet; earthDetune = p.edet;
  choirSpread = p.cspread; vibratoDepth = p.vib;
  driftScale = p.drift; amDepth = p.am;
  chordVol = p.chordVol; fmDepth = p.fmDepth; chordSpeed = p.chordSpeed;
  melodyVol = p.melVol; melodySpeed = p.melSpeed; melodyFM = p.melFM;
  melSustain = 0.5f;
  binauralVol = 0; binauralBeat = 0;
  currentProg = p.prog;
  currentMelStyle = p.melStyle;
  currentMelScale = p.melScale;
  loadRecipe(p.recipe);
  loadProgression();
  buildMelodyScale();
}

bool loadCustomPreset(int idx) {
  char key[6]; snprintf(key, sizeof(key), "sp%d", idx);
  Preferences p; p.begin("jesidi", true);
  SavedPreset sp;
  size_t len = p.getBytes(key, &sp, sizeof(sp));
  p.end();
  if (len != sizeof(sp) || sp.marker != 0xAA) return false;
  baseHz = sp.hz; carrierVol = sp.carrier; fifthVol = sp.fifth;
  padVol = sp.pad; earthVol = sp.earth; choirVol = sp.choir;
  warmth = sp.wrm; carrierDetune = sp.cdet; earthDetune = sp.edet;
  choirSpread = sp.cspread; vibratoDepth = sp.vib;
  driftScale = sp.drift; amDepth = sp.am;
  chordVol = sp.cvol; fmDepth = sp.fmd; chordSpeed = sp.cspd;
  melodyVol = sp.mvol; melodySpeed = sp.mspd; melodyFM = sp.mfm;
  melSustain = sp.msus;
  binauralVol = sp.bvol; binauralBeat = sp.bbeat;
  currentProg = sp.prog;
  currentMelStyle = sp.melStyle;
  currentMelScale = sp.melScale;
  loadRecipe(sp.recipe);
  loadProgression();
  buildMelodyScale();
  return true;
}

void saveCustomPreset(int idx) {
  if (idx < 0 || idx >= PRESET_COUNT) return;
  SavedPreset sp;
  sp.hz = baseHz; sp.carrier = carrierVol; sp.fifth = fifthVol;
  sp.pad = padVol; sp.earth = earthVol; sp.choir = choirVol;
  sp.wrm = warmth; sp.cdet = carrierDetune; sp.edet = earthDetune;
  sp.cspread = choirSpread; sp.vib = vibratoDepth;
  sp.drift = driftScale; sp.am = amDepth;
  sp.cvol = chordVol; sp.fmd = fmDepth; sp.cspd = chordSpeed;
  sp.mvol = melodyVol; sp.mspd = melodySpeed; sp.mfm = melodyFM;
  sp.msus = melSustain;
  sp.bvol = binauralVol; sp.bbeat = binauralBeat;
  sp.recipe = activeRecipe; sp.prog = currentProg;
  sp.melStyle = currentMelStyle; sp.melScale = currentMelScale;
  sp.marker = 0xAA;
  char key[6]; snprintf(key, sizeof(key), "sp%d", idx);
  Preferences p; p.begin("jesidi", false);
  p.putBytes(key, &sp, sizeof(sp));
  p.end();
}

void resetCustomPreset(int idx) {
  if (idx < 0 || idx >= PRESET_COUNT) return;
  char key[6]; snprintf(key, sizeof(key), "sp%d", idx);
  Preferences p; p.begin("jesidi", false);
  p.remove(key);
  p.end();
  applyFactory(idx);
  currentPreset = idx;
  needsRecalc = true;
}

void applyPreset(int idx) {
  if (idx < 0 || idx >= PRESET_COUNT) return;
  currentPreset = idx;
  currentUserSlot = -1;
  if (!loadCustomPreset(idx)) applyFactory(idx);
  needsRecalc = true;
}

// --- User slots (us0..us7) ---
void saveUserSlot(int slot) {
  if (slot < 0 || slot >= USER_SLOTS) return;
  SavedPreset sp;
  sp.hz = baseHz; sp.carrier = carrierVol; sp.fifth = fifthVol;
  sp.pad = padVol; sp.earth = earthVol; sp.choir = choirVol;
  sp.wrm = warmth; sp.cdet = carrierDetune; sp.edet = earthDetune;
  sp.cspread = choirSpread; sp.vib = vibratoDepth;
  sp.drift = driftScale; sp.am = amDepth;
  sp.cvol = chordVol; sp.fmd = fmDepth; sp.cspd = chordSpeed;
  sp.mvol = melodyVol; sp.mspd = melodySpeed; sp.mfm = melodyFM;
  sp.msus = melSustain;
  sp.bvol = binauralVol; sp.bbeat = binauralBeat;
  sp.recipe = activeRecipe; sp.prog = currentProg;
  sp.melStyle = currentMelStyle; sp.melScale = currentMelScale;
  sp.marker = 0xAA;
  char key[6]; snprintf(key, sizeof(key), "us%d", slot);
  Preferences p; p.begin("jesidi", false);
  p.putBytes(key, &sp, sizeof(sp));
  p.end();
}

bool loadUserSlot(int slot) {
  if (slot < 0 || slot >= USER_SLOTS) return false;
  char key[6]; snprintf(key, sizeof(key), "us%d", slot);
  Preferences p; p.begin("jesidi", true);
  SavedPreset sp;
  size_t len = p.getBytes(key, &sp, sizeof(sp));
  p.end();
  if (len != sizeof(sp) || sp.marker != 0xAA) return false;
  baseHz = sp.hz; carrierVol = sp.carrier; fifthVol = sp.fifth;
  padVol = sp.pad; earthVol = sp.earth; choirVol = sp.choir;
  warmth = sp.wrm; carrierDetune = sp.cdet; earthDetune = sp.edet;
  choirSpread = sp.cspread; vibratoDepth = sp.vib;
  driftScale = sp.drift; amDepth = sp.am;
  chordVol = sp.cvol; fmDepth = sp.fmd; chordSpeed = sp.cspd;
  melodyVol = sp.mvol; melodySpeed = sp.mspd; melodyFM = sp.mfm;
  melSustain = sp.msus;
  binauralVol = sp.bvol; binauralBeat = sp.bbeat;
  currentProg = sp.prog; currentMelStyle = sp.melStyle;
  currentMelScale = sp.melScale;
  loadRecipe(sp.recipe);
  loadProgression();
  buildMelodyScale();
  return true;
}

void clearUserSlot(int slot) {
  if (slot < 0 || slot >= USER_SLOTS) return;
  char key[6]; snprintf(key, sizeof(key), "us%d", slot);
  Preferences p; p.begin("jesidi", false);
  p.remove(key);
  p.end();
}

// ============================================
// MELODY COMPOSER
// ============================================
void createMelMotif() {
  uint8_t style = currentMelStyle;
  if (style >= MSTYLE_COUNT) style = 0;
  uint8_t cnt = CELL_COUNTS[style];
  if (cnt == 0) return;
  uint8_t ci = random(cnt);
  uint8_t clen = CELL_LENS[style][ci];
  if (clen == 0) clen = 1;

  // Copy cell
  melMem.cellLen = clen;
  int8_t cellMax = 0, cellMin = 0;
  for (uint8_t i = 0; i < clen; i++) {
    melMem.cell[i] = CELL_DATA[style][ci][i];
    if (melMem.cell[i] > cellMax) cellMax = melMem.cell[i];
    if (melMem.cell[i] < cellMin) cellMin = melMem.cell[i];
  }

  // Choose start degree
  int maxS = min((int)(MEL_SCALE_LEN - 1 - cellMax), (int)(MEL_SCALE_LEN * 0.65f));
  int minS = max((int)(-cellMin), (int)(MEL_SCALE_LEN * 0.2f));
  if (maxS < minS) maxS = minS;
  int startDeg = minS + random(max(1, maxS - minS + 1));

  // Convert to ratios
  melMem.motifLen = clen;
  for (uint8_t i = 0; i < clen; i++) {
    int deg = startDeg + melMem.cell[i];
    deg = constrain(deg, 0, MEL_SCALE_LEN - 1);
    melMem.motif[i] = melScale[deg];
  }
  int lastD = startDeg + melMem.cell[clen - 1];
  melMem.lastDeg = constrain(lastD, 0, MEL_SCALE_LEN - 1);
}

void varyMelMotif() {
  float r = (float)random(100) / 100.0f;
  if (r < 0.35f && melMem.cellLen > 0) {
    // Transpose ±1
    int shift = random(2) == 0 ? 1 : -1;
    int ns = constrain((int)melMem.lastDeg + shift, 0, MEL_SCALE_LEN - 4);
    melMem.phraseLen = melMem.cellLen;
    for (uint8_t i = 0; i < melMem.cellLen; i++) {
      int deg = constrain(ns + melMem.cell[i], 0, MEL_SCALE_LEN - 1);
      melMem.phraseNotes[i] = melScale[deg];
    }
    int lastD = ns + melMem.cell[melMem.cellLen - 1];
    melMem.lastDeg = constrain(lastD, 0, MEL_SCALE_LEN - 1);
  } else if (r < 0.55f) {
    // Reverse
    melMem.phraseLen = melMem.motifLen;
    for (uint8_t i = 0; i < melMem.motifLen; i++) {
      melMem.phraseNotes[i] = melMem.motif[melMem.motifLen - 1 - i];
    }
  } else {
    // Repeat
    melMem.phraseLen = melMem.motifLen;
    for (uint8_t i = 0; i < melMem.motifLen; i++) {
      melMem.phraseNotes[i] = melMem.motif[i];
    }
  }
}

bool nextMelodyNote() {
  if (melMem.silenceLeft > 0) { melMem.silenceLeft--; return false; }

  if (!melMem.inPhrase) {
    float d = (float)random(100) / 100.0f;
    bool has = melMem.motifLen > 0;

    if (d < 0.25f || !has) {
      createMelMotif();
      melMem.phraseLen = melMem.motifLen;
      for (uint8_t i = 0; i < melMem.motifLen; i++) melMem.phraseNotes[i] = melMem.motif[i];
      melMem.phraseIdx = 0;
      melMem.motifAge = 0;
      melMem.inPhrase = true;
    } else if (d < 0.75f) {
      melMem.motifAge++;
      if (melMem.motifAge > 3) {
        varyMelMotif();
      } else {
        melMem.phraseLen = melMem.motifLen;
        for (uint8_t i = 0; i < melMem.motifLen; i++) melMem.phraseNotes[i] = melMem.motif[i];
      }
      melMem.phraseIdx = 0;
      melMem.inPhrase = true;
    } else {
      melMem.silenceLeft = 2 + random(3);
      return false;
    }
  }

  if (melMem.inPhrase && melMem.phraseIdx < melMem.phraseLen) {
    melTargetFreq = baseHz * melMem.phraseNotes[melMem.phraseIdx];
    melMem.phraseIdx++;
    if (melMem.phraseIdx >= melMem.phraseLen) {
      melMem.inPhrase = false;
      if (random(100) < 50 && melMem.motifLen > 0) {
        varyMelMotif();
        melMem.phraseIdx = 0;
        melMem.inPhrase = true;
        melMem.silenceLeft = 1;
      } else {
        melMem.silenceLeft = 2 + random(3);
      }
    }
    return true;
  }
  return false;
}

// ============================================
// SYNTHESIS
// ============================================
void computeFreqs() {
  float hz = baseHz;
  float chz = hz * 0.5f;
  float cdet = carrierDetune;
  float edet = earthDetune;
  float csprd = choirSpread;
  float wrm = warmth;

  float dr = powf(2.0f, cdet / 1200.0f);
  carrierFreq[0] = chz * activeCarrierRatio[0];
  carrierFreq[1] = chz * activeCarrierRatio[1] * dr;
  carrierFreq[2] = chz * activeCarrierRatio[2] / dr;
  fifthFreq = chz * 1.5f;
  // 7 cents es constante: powf(2, 7/1200) = 1.00405
  padFreq[0] = hz * 1.00405f;
  padFreq[1] = hz / 1.00405f;

  for (int i = 0; i < EARTH_COUNT; i++) {
    if (i % 2 == 1 && edet > 0) {
      float baseR = earthRatio[i - 1];
      float offset = earthRatio[i] - baseR;
      earthFreq[i] = hz * (baseR + offset * (edet / 0.3f));
    } else {
      earthFreq[i] = hz * earthRatio[i];
    }
  }

  for (int i = 0; i < CHOIR_COUNT; i++) {
    float sc = ((i % 2 == 0) ? 1.0f : -1.0f) * csprd * ((float)(i / 2 + 1) / 4.0f);
    choirFreq[i] = hz * choirRatioArr[i] * powf(2.0f, sc / 1200.0f);
    choirVibRate[i] = 4.5f + i * 0.3f;
  }

  float wc = 250.0f * powf(20.0f, 1.0f - wrm);
  float rc = 1.0f / (2.0f * M_PI * wc);
  float dt = 1.0f / (float)SAMPLE_RATE;
  lpAlpha = dt / (rc + dt);
}

float generateSample() {

  // Cache volatile reads once per sample
  float cv   = carrierVol;
  float fv   = fifthVol;
  float pv   = padVol;
  float ev   = earthVol;
  float chv  = choirVol;
  float cdv  = chordVol;
  float mv   = melodyVol;
  float fd   = fmDepth;
  float mfm  = melodyFM;
  float ds   = driftScale;
  float amd  = amDepth;
  float vbd  = vibratoDepth;
  float mvol = masterVol;
  float cspd = chordSpeed;
  float mspd = melodySpeed;

  float out = 0;

  // Carrier
  for (int i = 0; i < 3; i++) {
    out += lkT(carrierPhase[i]) * cv / 3.0f;
    carrierPhase[i] = adv(carrierPhase[i], carrierFreq[i]);
  }

  // Fifth
  out += lkS(fifthPhase) * fv;
  fifthPhase = adv(fifthPhase, fifthFreq);

  // Pads
  for (int i = 0; i < 2; i++) {
    out += lkS(padPhase[i]) * pv / 2.0f;
    padPhase[i] = adv(padPhase[i], padFreq[i]);
  }

  // Earth
  float eMix = 0;
  for (int i = 0; i < EARTH_COUNT; i++) {
    float freq = earthFreq[i];
    if (earthDriftRate[i] > 0) {
      freq += lkS(earthDriftPh[i]) * earthDriftAmt[i] * ds;
      earthDriftPh[i] = adv(earthDriftPh[i], earthDriftRate[i] * ds);
    }
    float am = 1.0f;
    if (amd > 0 && (i % 2 == 0)) {
      float amRate = 0.08f + i * 0.015f;
      am = 1.0f - amd * 0.5f + amd * 0.5f * lkS(earthAmPh[i]);
      earthAmPh[i] = adv(earthAmPh[i], amRate);
    }
    if (earthTri[i]) eMix += lkT(earthPhase[i]) * earthGainArr[i] * am;
    else             eMix += lkS(earthPhase[i]) * earthGainArr[i] * am;
    earthPhase[i] = adv(earthPhase[i], freq);
  }
  out += eMix * ev;

  // Choir
  if (chv > 0.001f) {
    float cMix = 0;
    for (int i = 0; i < CHOIR_COUNT; i++) {
      float vib = lkS(choirVibPh[i]) * vbd * 3.0f;
      float freq = choirFreq[i] + vib;
      choirVibPh[i] = adv(choirVibPh[i], choirVibRate[i]);
      float am = 0.6f + 0.4f * lkS(choirAmPh[i]);
      choirAmPh[i] = adv(choirAmPh[i], 0.12f + i * 0.03f);
      cMix += lkS(choirPhase[i]) * choirGainArr[i] * am;
      choirPhase[i] = adv(choirPhase[i], freq);
    }
    out += cMix * chv;
  }

  // Chord FM voices
  if (cdv > 0.001f && currentProg > 0) {
    chordSampleCount++;
    uint32_t samplesPerChord = (uint32_t)(cspd * SAMPLE_RATE);
    if (chordSampleCount >= samplesPerChord) {
      chordSampleCount = 0;
      chordIdx = (chordIdx + 1) % CHORDS_PER_PROG;
      for (int i = 0; i < 3; i++) {
        chordTargetFreq[i] = baseHz * PROGS[currentProg][chordIdx][i];
      }
    }
    float progress = (float)chordSampleCount / (float)samplesPerChord;
    float env = 1.0f;
    if (progress < 0.15f) env = progress / 0.15f;
    else if (progress > 0.85f) env = (1.0f - progress) / 0.15f;

    float cMix = 0;
    for (int i = 0; i < 3; i++) {
      chordCurrentFreq[i] += (chordTargetFreq[i] - chordCurrentFreq[i]) * chordGlideAlpha;
      float modVal = lkS(chordModPh[i]) * fd;
      chordModPh[i] = adv(chordModPh[i], chordCurrentFreq[i] * 2.0f);
      float ph = chordCarrPh[i] + modVal;
      ph = ph - (float)((int)ph);
      float am = 0.7f + 0.3f * lkS(chordAmPh[i]);
      chordAmPh[i] = adv(chordAmPh[i], 0.06f + i * 0.02f);
      cMix += lkS(ph) * CHORD_GAINS[i] * am * env;
      chordCarrPh[i] = adv(chordCarrPh[i], chordCurrentFreq[i]);
    }
    out += cMix * cdv;
  }

  // Melody FM voice
  if (mv > 0.001f) {
    melSampleCount++;
    uint32_t samplesPerNote = (uint32_t)(mspd * SAMPLE_RATE);
    if (melSampleCount >= samplesPerNote) {
      melSampleCount = 0;
      if (nextMelodyNote()) {
        melEnvLevel = 1.0f;
      }
    }
    melEnvLevel *= melDecayRate;
    if (melEnvLevel < melSustainFloor) melEnvLevel = melSustainFloor;
    melFreq += (melTargetFreq - melFreq) * melGlideAlpha;
    float mHz = melFreq * 2.0f;
    float mModVal = lkS(melModPh) * mfm;
    melModPh = adv(melModPh, mHz * 2.0f);
    float mVib = lkS(melVibPh) * 0.8f;
    melVibPh = adv(melVibPh, 5.2f);
    float mPh = melCarrPh + mModVal;
    mPh = mPh - (float)((int)mPh);
    out += lkS(mPh) * melEnvLevel * mv * 0.7f;
    melCarrPh = adv(melCarrPh, mHz + mVib);
  }

  out *= mvol;
  lpState += lpAlpha * (out - lpState);
  out = softClip(lpState);
  return out;
}

// --- I2S buffer ---
int16_t i2sBuf[DMA_BUF_LEN * 2];

void audioTask(void *param) {
  Serial.println("[core1] Audio running");
  for (;;) {
    // Recalc fuera del sample loop — powf() solo 1 vez por buffer
    if (needsRecalc) { computeFreqs(); needsRecalc = false; }
    float bv = binauralVol;
    float bb = binauralBeat;
    float bHz = baseHz;
    for (int i = 0; i < DMA_BUF_LEN; i++) {
      float s = generateSample();
      float bL = 0, bR = 0;
      if (bv > 0.001f && bb > 0.01f) {
        bL = lkS(binPhaseL) * bv;
        bR = lkS(binPhaseR) * bv;
        binPhaseL = adv(binPhaseL, bHz);
        binPhaseR = adv(binPhaseR, bHz + bb);
      }
      i2sBuf[i * 2]     = (int16_t)((s + bL) * 5000.0f);
      i2sBuf[i * 2 + 1] = (int16_t)((s + bR) * 5000.0f);
    }
    size_t written;
    i2s_write(I2S_NUM_0, i2sBuf, DMA_BUF_LEN * 4, &written, portMAX_DELAY);
  }
}

// ============================================
// WEB
// ============================================
WebServer server(80);
DNSServer dnsServer;
Preferences prefs;
volatile bool needsSave = false;
unsigned long lastChangeTime = 0;

const char HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>JESIDI-FM</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#0a0a0a;color:#ccc;font-family:monospace;padding:16px;display:flex;flex-direction:column;align-items:center}
h1{font-size:14px;letter-spacing:4px;color:#666;margin-bottom:4px}
.sub{font-size:10px;color:#444;margin-bottom:12px}
#ps{display:flex;gap:4px;flex-wrap:wrap;justify-content:center;max-width:380px;margin-bottom:10px}
.p{background:rgba(255,255,255,0.05);border:1px solid rgba(255,255,255,0.12);color:#777;font-family:monospace;font-size:8px;padding:5px 7px;border-radius:4px;cursor:pointer;letter-spacing:1px}
.p:hover{background:rgba(255,255,255,0.12)}
.p.a{background:rgba(180,160,255,0.12);border-color:rgba(180,160,255,0.3);color:#b8a0ff}
#info{max-width:360px;text-align:center;font-size:10px;color:#555;line-height:1.5;margin-bottom:8px;min-height:28px}
.s{font-size:9px;color:#444;letter-spacing:2px;margin:6px 0 4px;text-transform:uppercase}
.c{width:100%;max-width:340px;margin-bottom:6px}
.c label{display:flex;justify-content:space-between;font-size:10px;color:#555;margin-bottom:2px}
.c label span{color:#888}
input[type=range]{-webkit-appearance:none;width:100%;height:22px;background:transparent}
input[type=range]::-webkit-slider-runnable-track{height:3px;background:#222;border-radius:2px}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:18px;height:18px;background:#777;border-radius:50%;margin-top:-8px;cursor:pointer}
.bg{display:flex;gap:3px;flex-wrap:wrap;margin:2px 0 6px}
.b{background:rgba(255,255,255,0.05);border:1px solid rgba(255,255,255,0.12);color:#666;font-family:monospace;font-size:8px;padding:4px 6px;border-radius:3px;cursor:pointer}
.b.a{background:rgba(100,200,255,0.12);border-color:rgba(100,200,255,0.3);color:#8cf}
</style></head><body>
<h1>JESIDI-FM</h1>
<div class="sub">instrumento meditativo</div>
<div id="ps"></div>
<div id="info"></div>
<div style="display:flex;gap:6px;margin:6px 0 4px"><button class="b" onclick="Sv()">GUARDAR</button><button class="b" onclick="Rst()">RESET</button></div>
<div class="s" style="margin-top:8px">MIS PRESETS</div>
<div id="us"></div>
<div id="ct"></div>
<script>
var PN=['DRONE','VOCES','OM','CATEDRAL','GAMELAN','SEPTIMAL','OCEANO','CRISTAL','ABISMO','AURORA','CUENCO','ACORDES','MANTRA','PROCESION'];
var PI=['Drone base — intervalos consonantes','Coro 8 voces — vibrato humano','136.1Hz — OM sagrado','Do grave — quintas pitagoricas','Campanas de bronce — Bali','Armonico 7 — blues note','Sub-graves — mareas','432Hz — afinacion natural','D1 — lo mas profundo','3as y 6as — luminosidad','Cuenco tibetano','Acordes FM + melodia','OM + acordes + campanas','Procesion medieval'];
var SL=[
['vol','VOLUMEN',0,100,1,'%',0],
['hz','FRECUENCIA',27,963,0.1,' Hz',0],
['carrier','CARRIER',0,100,1,'',1],
['fifth','QUINTA',0,100,1,'',1],
['pad','PADS',0,100,1,'',1],
['earth','EARTH',0,100,1,'',1],
['choir','CORO',0,100,1,'',1],
['cvol','ACORDE VOL',0,100,1,'',2],
['fmd','FM DEPTH',0,100,1,'',2],
['cspd','CHORD SPD s',4,40,1,'',2],
['mvol','MELODY VOL',0,50,1,'',3],
['mspd','NOTE SPD s',2,20,0.5,'',3],
['mfm','MELODY FM',0,100,1,'',3],
['msus','SUSTAIN',0,100,1,'%',3],
['bvol','BINAURAL VOL',0,100,1,'',4],
['warmth','WARMTH',0,100,1,'',5],
['edet','EARTH DET',0,200,1,'',5],
['am','AM DEPTH',0,100,1,'',5]
];
var SEC=['MASTER','CAPAS','ACORDES FM','MELODIA','BINAURAL','TEXTURA'];
var ph='';
for(var i=0;i<PN.length;i++)ph+='<button class="p" onclick="Pr('+i+')">'+PN[i]+'</button>';
document.getElementById('ps').innerHTML=ph;
 var uh='';for(var i=0;i<8;i++)uh+='<button class="p" id="us'+i+'" onclick="Us('+i+')">'+(i+1)+'</button>';
document.getElementById('us').innerHTML=uh;
var cs=-1,sh='';
SL.forEach(function(s){
if(s[6]!=cs){cs=s[6];sh+='<div class="s">'+SEC[cs]+'</div>';}
sh+='<div class="c"><label>'+s[1]+' <span id="v_'+s[0]+'"></span></label>';
sh+='<input type="range" id="'+s[0]+'" min="'+s[2]+'" max="'+s[3]+'" step="'+s[4]+'" value="0" oninput="C(\''+s[0]+'\',this.value)"></div>';
 if(s[0]=='hz'){sh+='<div class="bg" id="nts">';
 var NT=[['OM',136.1],['174',174],['285',285],['396',396],['417',417],['432',432],['528',528],['639',639],['741',741],['852',852],['963',963]];
 NT.forEach(function(n){sh+='<button class="b" onclick="Fq('+n[1]+')">'+n[0]+'</button>';});
 sh+='</div>';}
 if(s[0]=='bvol'){sh+='<div class="bg" id="bnb">';
 var BN=[['OFF',0],['DELTA 2',2],['THETA 6',6],['ALPHA 10',10],['BETA 20',20],['GAMMA 40',40]];
 BN.forEach(function(n){sh+='<button class="b" onclick="Bb('+n[1]+')">'+n[0]+'</button>';});
 sh+='</div>';}
});
var STN=['CONTEMPL','CAMPANA','NARRATIVO','ONDULANTE','ESPACIAL'];
var SCN=['Pentatonica','Pura','Luminosa','Profunda','Quintas'];
sh+='<div class="c"><label>FRASES <span id="v_sty"></span></label><div class="bg" id="stb">';
for(var i=0;i<STN.length;i++)sh+='<button class="b" onclick="Bs('+i+')">'+STN[i]+'</button>';
sh+='</div></div>';
sh+='<div class="c"><label>ESCALA <span id="v_scl"></span></label><div class="bg" id="scb">';
for(var i=0;i<SCN.length;i++)sh+='<button class="b" onclick="Bc('+i+')">'+SCN[i]+'</button>';
sh+='</div></div>';
document.getElementById('ct').innerHTML=sh;
 var U=function(k,v){var el=document.getElementById('v_'+k);if(!el)return;var s=SL.find(function(x){return x[0]==k;});if(s)el.textContent=(s[4]<1?parseFloat(v).toFixed(1):Math.round(v))+s[5];};
 var C=function(k,v){U(k,v);var x=new XMLHttpRequest();x.open('GET','/set?'+k+'='+v);x.send();};
 var Pr=function(i){var x=new XMLHttpRequest();x.onload=function(){L();};x.open('GET','/set?preset='+i);x.send();document.querySelectorAll('#ps .p').forEach(function(b,j){b.classList.toggle('a',i==j);});uHL();activeSlot=-1;document.getElementById('info').textContent=PI[i]||'';};
 var Fq=function(v){document.getElementById('hz').value=v;C('hz',v);};
 var activeSlot=-1;
 var Sv=function(){var x=new XMLHttpRequest();x.open('GET','/save');x.send();document.getElementById('info').textContent=activeSlot>=0?'Slot '+(activeSlot+1)+' guardado':'Preset guardado';};
 var Rst=function(){var x=new XMLHttpRequest();x.onload=function(){L();};x.open('GET','/resetpr');x.send();document.getElementById('info').textContent=activeSlot>=0?'Slot '+(activeSlot+1)+' borrado':'Preset restaurado';activeSlot=-1;uHL();};
 var Us=function(i){var x=new XMLHttpRequest();x.onload=function(){if(this.responseText=='loaded')L();else document.getElementById('info').textContent='Slot '+(i+1)+' vacio — ajusta y pulsa GUARDAR';};x.open('GET','/uslot?s='+i);x.send();activeSlot=i;document.querySelectorAll('.p').forEach(function(b){b.classList.remove('a');});document.getElementById('us'+i).classList.add('a');};
 var uHL=function(){for(var i=0;i<8;i++)document.getElementById('us'+i).classList.remove('a');};
 var BBV=[0,2,6,10,20,40];
 var Bb=function(v){var x=new XMLHttpRequest();x.open('GET','/set?bb='+v);x.send();document.querySelectorAll('#bnb .b').forEach(function(b,j){b.classList.toggle('a',BBV[j]==v);});};
 var Bs=function(i){C('sty',i);document.getElementById('v_sty').textContent=STN[i];document.querySelectorAll('#stb .b').forEach(function(b,j){b.classList.toggle('a',i==j);});};
 var Bc=function(i){C('scl',i);document.getElementById('v_scl').textContent=SCN[i];document.querySelectorAll('#scb .b').forEach(function(b,j){b.classList.toggle('a',i==j);});};
 var L=function(){var x=new XMLHttpRequest();x.onload=function(){try{var d=JSON.parse(this.responseText);for(var k in d){var el=document.getElementById(k);if(el){el.value=d[k];U(k,d[k]);}}if(d.preset!==undefined){document.querySelectorAll('.p').forEach(function(b,j){b.classList.toggle('a',j==d.preset);});document.getElementById('info').textContent=PI[d.preset]||'';}if(d.sty!==undefined){document.getElementById('v_sty').textContent=STN[d.sty]||'';document.querySelectorAll('#stb .b').forEach(function(b,j){b.classList.toggle('a',j==d.sty);});}if(d.scl!==undefined){document.getElementById('v_scl').textContent=SCN[d.scl]||'';document.querySelectorAll('#scb .b').forEach(function(b,j){b.classList.toggle('a',j==d.scl);});}}catch(e){}};x.open('GET','/state');x.send();};
L();
</script></body></html>)rawliteral";

void webTask(void *param) {
  Serial.println("[core0] Iniciando WiFi...");
  WiFi.mode(WIFI_AP);
  WiFi.softAP("JESIDI-FM", NULL, 1, 0, 4);
  delay(1000);
  Serial.printf("[core0] AP IP: %s\n", WiFi.softAPIP().toString().c_str());

  server.on("/", []() { server.send(200, "text/html", HTML); });

  server.on("/state", []() {
    char buf[512];
    snprintf(buf, sizeof(buf),
      "{\"preset\":%d,\"vol\":%.0f,\"hz\":%.1f,"
      "\"carrier\":%.0f,\"fifth\":%.0f,\"pad\":%.0f,\"earth\":%.0f,\"choir\":%.0f,"
      "\"cvol\":%.0f,\"fmd\":%.0f,\"cspd\":%.0f,"
      "\"mvol\":%.0f,\"mspd\":%.1f,\"mfm\":%.0f,\"msus\":%.0f,"
      "\"bvol\":%.0f,\"bb\":%.1f,"
      "\"warmth\":%.0f,\"edet\":%.0f,\"am\":%.0f,"
      "\"sty\":%d,\"scl\":%d}",
      currentPreset,
      masterVol * 100.0f, baseHz,
      carrierVol*100, fifthVol*100, padVol*100, earthVol*100, choirVol*100,
      chordVol*100, fmDepth*100, chordSpeed,
      melodyVol*100, melodySpeed, melodyFM*100, melSustain*100,
      binauralVol*100, binauralBeat,
      warmth*100, earthDetune*100, amDepth*100,
      (int)currentMelStyle, (int)currentMelScale);
    server.send(200, "application/json", buf);
  });

  server.on("/set", []() {
    if (server.hasArg("preset")) applyPreset(server.arg("preset").toInt());
    if (server.hasArg("vol"))     masterVol = server.arg("vol").toFloat() / 100.0f;
    if (server.hasArg("hz"))      { baseHz = server.arg("hz").toFloat(); needsRecalc = true; }
    if (server.hasArg("carrier")) carrierVol = server.arg("carrier").toFloat() / 100.0f;
    if (server.hasArg("fifth"))   fifthVol = server.arg("fifth").toFloat() / 100.0f;
    if (server.hasArg("pad"))     padVol = server.arg("pad").toFloat() / 100.0f;
    if (server.hasArg("earth"))   earthVol = server.arg("earth").toFloat() / 100.0f;
    if (server.hasArg("choir"))   choirVol = server.arg("choir").toFloat() / 100.0f;
    if (server.hasArg("warmth"))  { warmth = server.arg("warmth").toFloat() / 100.0f; needsRecalc = true; }
    if (server.hasArg("cdet"))    { carrierDetune = server.arg("cdet").toFloat(); needsRecalc = true; }
    if (server.hasArg("edet"))    { earthDetune = server.arg("edet").toFloat() / 100.0f; needsRecalc = true; }
    if (server.hasArg("cspread")) { choirSpread = server.arg("cspread").toFloat(); needsRecalc = true; }
    if (server.hasArg("vib"))     vibratoDepth = server.arg("vib").toFloat() / 100.0f;
    if (server.hasArg("drift"))   driftScale = server.arg("drift").toFloat() / 100.0f;
    if (server.hasArg("am"))      amDepth = server.arg("am").toFloat() / 100.0f;
    if (server.hasArg("cvol"))    chordVol = server.arg("cvol").toFloat() / 100.0f;
    if (server.hasArg("fmd"))     fmDepth = server.arg("fmd").toFloat() / 100.0f;
    if (server.hasArg("cspd"))    chordSpeed = server.arg("cspd").toFloat();
    if (server.hasArg("mvol"))    melodyVol = server.arg("mvol").toFloat() / 100.0f;
    if (server.hasArg("mspd"))    { melodySpeed = server.arg("mspd").toFloat(); updateMelDecay(); }
    if (server.hasArg("mfm"))     melodyFM = server.arg("mfm").toFloat() / 100.0f;
    if (server.hasArg("msus"))    { melSustain = server.arg("msus").toFloat() / 100.0f; updateMelDecay(); }
    if (server.hasArg("sty"))     { currentMelStyle = server.arg("sty").toInt(); melMem.motifLen=0; melMem.inPhrase=false; }
    if (server.hasArg("scl"))     { currentMelScale = server.arg("scl").toInt(); buildMelodyScale(); }
    if (server.hasArg("bvol"))    binauralVol = server.arg("bvol").toFloat() / 100.0f;
    if (server.hasArg("bb"))      binauralBeat = server.arg("bb").toFloat();
    needsSave = true;
    lastChangeTime = millis();
    server.send(200, "text/plain", "ok");
  });

  server.on("/save", []() {
    if (currentUserSlot >= 0) saveUserSlot(currentUserSlot);
    else saveCustomPreset(currentPreset);
    server.send(200, "text/plain", "saved");
  });

  server.on("/resetpr", []() {
    if (currentUserSlot >= 0) {
      clearUserSlot(currentUserSlot);
      server.send(200, "text/plain", "cleared");
    } else {
      resetCustomPreset(currentPreset);
      server.send(200, "text/plain", "reset");
    }
  });

  server.on("/uslot", []() {
    if (!server.hasArg("s")) { server.send(400, "text/plain", "no slot"); return; }
    int slot = server.arg("s").toInt();
    if (slot < 0 || slot >= USER_SLOTS) { server.send(400, "text/plain", "bad slot"); return; }
    currentUserSlot = slot;
    currentPreset = -1;
    if (loadUserSlot(slot)) {
      needsRecalc = true;
      server.send(200, "text/plain", "loaded");
    } else {
      server.send(200, "text/plain", "empty");
    }
  });

  server.on("/ping", []() { server.send(200, "text/plain", "pong"); });

  server.onNotFound([]() {
    server.sendHeader("Location", "http://192.168.4.1/");
    server.send(302, "text/plain", "");
  });

  dnsServer.start(53, "*", WiFi.softAPIP());
  server.begin();
  Serial.println("[core0] Web + DNS OK");

  unsigned long lastStatus = 0;
  for (;;) {
    dnsServer.processNextRequest();
    server.handleClient();

    // NVS save with 2s debounce
    if (needsSave && (millis() - lastChangeTime > 2000)) {
      needsSave = false;
      prefs.begin("jesidi", false);
      prefs.putInt("preset", currentPreset);
      prefs.putFloat("vol", masterVol);
      prefs.putFloat("hz", baseHz);
      prefs.putFloat("carrier", carrierVol);
      prefs.putFloat("fifth", fifthVol);
      prefs.putFloat("pad", padVol);
      prefs.putFloat("earth", earthVol);
      prefs.putFloat("choir", choirVol);
      prefs.putFloat("warmth", warmth);
      prefs.putFloat("cdet", carrierDetune);
      prefs.putFloat("edet", earthDetune);
      prefs.putFloat("cspread", choirSpread);
      prefs.putFloat("vib", vibratoDepth);
      prefs.putFloat("drift", driftScale);
      prefs.putFloat("am", amDepth);
      prefs.putFloat("cvol", chordVol);
      prefs.putFloat("fmd", fmDepth);
      prefs.putFloat("cspd", chordSpeed);
      prefs.putFloat("mvol", melodyVol);
      prefs.putFloat("mspd", melodySpeed);
      prefs.putFloat("mfm", melodyFM);
      prefs.putFloat("msus", melSustain);
      prefs.putFloat("bvol", binauralVol);
      prefs.putFloat("bb", binauralBeat);
      prefs.putUChar("sty", currentMelStyle);
      prefs.putUChar("scl", currentMelScale);
      prefs.end();
      Serial.printf("[NVS] Guardado preset %d\n", currentPreset);
    }

    if (millis() - lastStatus > 10000) {
      lastStatus = millis();
      Serial.printf("[core0] WiFi:%d heap:%d\n", WiFi.softAPgetStationNum(), ESP.getFreeHeap());
    }
    delay(2);
  }
}

// ============================================
// SETUP
// ============================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== JESIDI-FM Synth ===");

  buildTables();

  // Load from NVS
  prefs.begin("jesidi", true);
  int savedPreset = prefs.getInt("preset", 0);
  applyPreset(savedPreset);
  masterVol     = prefs.getFloat("vol", masterVol);
  if (masterVol > 1.0f) masterVol = 0.75f; // migrar valor antiguo
  baseHz        = prefs.getFloat("hz", baseHz);
  carrierVol    = prefs.getFloat("carrier", carrierVol);
  fifthVol      = prefs.getFloat("fifth", fifthVol);
  padVol        = prefs.getFloat("pad", padVol);
  earthVol      = prefs.getFloat("earth", earthVol);
  choirVol      = prefs.getFloat("choir", choirVol);
  warmth        = prefs.getFloat("warmth", warmth);
  carrierDetune = prefs.getFloat("cdet", carrierDetune);
  earthDetune   = prefs.getFloat("edet", earthDetune);
  choirSpread   = prefs.getFloat("cspread", choirSpread);
  vibratoDepth  = prefs.getFloat("vib", vibratoDepth);
  driftScale    = prefs.getFloat("drift", driftScale);
  amDepth       = prefs.getFloat("am", amDepth);
  chordVol      = prefs.getFloat("cvol", chordVol);
  fmDepth       = prefs.getFloat("fmd", fmDepth);
  chordSpeed    = prefs.getFloat("cspd", chordSpeed);
  melodyVol     = prefs.getFloat("mvol", melodyVol);
  melodySpeed   = prefs.getFloat("mspd", melodySpeed);
  melodyFM      = prefs.getFloat("mfm", melodyFM);
  melSustain    = prefs.getFloat("msus", melSustain);
  binauralVol   = prefs.getFloat("bvol", binauralVol);
  binauralBeat  = prefs.getFloat("bb", binauralBeat);
  currentMelStyle = prefs.getUChar("sty", currentMelStyle);
  currentMelScale = prefs.getUChar("scl", currentMelScale);
  prefs.end();
  Serial.printf("NVS: preset=%d hz=%.1f\n", savedPreset, baseHz);

  buildMelodyScale();
  computeFreqs();

  i2s_config_t i2s_cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = DMA_BUF_COUNT,
    .dma_buf_len = DMA_BUF_LEN,
    .use_apll = true,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_cfg = {
    .mck_io_num = I2S_MCLK,
    .bck_io_num = I2S_BCK,
    .ws_io_num = I2S_LCK,
    .data_out_num = I2S_DOUT,
    .data_in_num = I2S_PIN_NO_CHANGE
  };

  i2s_driver_install(I2S_NUM_0, &i2s_cfg, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pin_cfg);
  i2s_zero_dma_buffer(I2S_NUM_0);
  Serial.println("I2S OK");

  xTaskCreatePinnedToCore(audioTask, "audio", 8192, NULL, configMAX_PRIORITIES - 1, NULL, 1);
  xTaskCreatePinnedToCore(webTask, "web", 16384, NULL, 5, NULL, 0);

  Serial.printf("OK — heap: %d\n", ESP.getFreeHeap());
}

void loop() {
  delay(5000);
}
