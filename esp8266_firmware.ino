/**
 * ╔══════════════════════════════════════════════════════════════════════════╗
 * ║              V0rtexOS Dongle — ESP8266 Advanced Firmware               ║
 * ║                          EROFS/ISO Edition v2.0                        ║
 * ╠══════════════════════════════════════════════════════════════════════════╣
 * ║  FEATURES                                                               ║
 * ║  • Multi-SSID fallback       • LED de status (5 padrões)               ║
 * ║  • Cache LittleFS            • Fingerprint de hardware (ChipID+MAC)    ║
 * ║  • Heartbeat avançado        • Protocolo Serial bidirecional           ║
 * ║  • Exponential backoff       • Anti-replay (nonce incremental)         ║
 * ║  • RTC memory reboot counter • Watchdog de software                    ║
 * ╠══════════════════════════════════════════════════════════════════════════╣
 * ║  Board : ESP8266 (NodeMCU v3 / Wemos D1 Mini)                         ║
 * ║  Baud  : 115200                                                         ║
 * ║  Flash : 4 MB  (Tools → Flash Size → "4MB (FS:2MB)")                  ║
 * ║  Libs  : ESP8266WiFi, ESP8266HTTPClient, WiFiClientSecureBearSSL,      ║
 * ║          LittleFS, Ticker  — todas no ESP8266 Arduino core ≥ 3.1      ║
 * ║  OLED  : Adafruit SSD1306 + Adafruit GFX Library (Library Manager)    ║
 * ║  MPU6050: MPU6050_light by rfetick (Library Manager)                  ║
 * ║  Pinos OLED : SDA→D2(GPIO4) SCL→D1(GPIO5) VCC→3.3V GND→GND          ║
 * ║  Pinos MPU  : SDA→D2(GPIO4) SCL→D1(GPIO5) VCC→3.3V GND→GND AD0→GND  ║
 * ║  Touch TTP223: SINAL→D6(GPIO12)  VCC→3.3V  GND→GND                   ║
 * ╚══════════════════════════════════════════════════════════════════════════╝
 *
 * ESTRUTURA DOS ARQUIVOS
 * ──────────────────────
 *  esp8266_firmware.ino   — sketch principal
 *  v0rtex_types.h         — enums e structs (incluído aqui)
 *
 * POR QUÊ UM .h SEPARADO?
 * O Arduino IDE auto-gera protótipos das funções do .ino e os insere logo
 * após os #includes.  Se LedState ficasse no .ino como código inline, o
 * protótipo "void setLedState(LedState)" seria gerado ANTES da definição
 * do enum → "LedState was not declared in this scope".
 * Colocando os tipos em v0rtex_types.h (um #include normal), eles já estão
 * disponíveis quando o compilador vê os protótipos auto-gerados.
 */

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 1 — INCLUDES
// ADC_MODE DEVE vir depois de user_interface.h e SEM ponto-e-vírgula:
// expande para uma definição de função (não uma declaração).
// ═══════════════════════════════════════════════════════════════════════════

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClientSecureBearSSL.h>
#include <LittleFS.h>
#include <user_interface.h>   // RTC memory, system_rtc_mem_*
#include <Ticker.h>
#include <ESP8266WebServer.h>  // SoftAP fallback web server
#include <bearssl/bearssl_hash.h>  // SHA-256 nativo do BearSSL (sem biblioteca extra)
#include "v0rtex_types.h"     // LedState, FaceState, WifiCredential, RtcData — ANTES dos protótipos
#include <Wire.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MPU6050_light.h>

ADC_MODE(ADC_VCC)             // ADC interno mede Vcc do chip; desabilita pino A0

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 2 — CONFIGURAÇÃO (edite antes de flashar)
// ═══════════════════════════════════════════════════════════════════════════

// Redes Wi-Fi em ordem de prioridade
static const WifiCredential WIFI_LIST[] = {
    { "AUGUSTO",       "kripton10"   },
    { "AUGUSTO_5G",    "kripton10"   },
    { "V0RTEX_MOBILE", "v0rtex2025"  },
};
static const uint8_t WIFI_LIST_COUNT =
    (uint8_t)(sizeof(WIFI_LIST) / sizeof(WIFI_LIST[0]));

static const char* CONFIG_URL =
    "https://raw.githubusercontent.com/V0rtexLinux/v0rtex-dongle-config/refs/heads/main/v0rtex_config.json";

static const char* DONGLE_ID = "";   // deixe "" para usar Chip ID automático

// Timeouts e limites
static const size_t        MAX_PAYLOAD          = 768;
static const unsigned long HEARTBEAT_MS         = 2000UL;
static const unsigned long WIFI_TIMEOUT_MS      = 20000UL;
static const unsigned long HTTP_TIMEOUT_MS      = 10000UL;
static const uint8_t       HTTP_MAX_RETRIES     = 10;
static const unsigned long HTTP_RETRY_BASE_MS   = 1500UL;
static const unsigned long SOFT_WDT_TIMEOUT_MS  = 10000UL;
static const uint8_t       MAX_WIFI_ROUNDS      = 10;

static const uint8_t  LED_PIN      = LED_BUILTIN;       // GPIO2 no NodeMCU (lógica invertida)
static const char*    CACHE_FILE   = "/v0rtex_cache.json";
static const char*    WIFI_EX_FILE = "/wifi_extra.cfg";  // rede salva via comando ADDWIFI
static const uint32_t RTC_MAGIC    = 0xDEADBEEFUL;

// Fallback SoftAP (quando nenhuma rede da lista conecta)
static const char*         AP_SSID         = "V0RTEX_DONGLE";   // SSID do hotspot de emergência
static const char*         AP_PASS         = "v0rtex2025";       // senha do hotspot
static const unsigned long AP_WAIT_MS      = 60000UL;            // aguarda 60 s por POST /config
// Config embutido usado como ÚLTIMO recurso (edite conforme necessário)
static const char*         FALLBACK_CONFIG =
    "{\"authorized\":true,\"source\":\"hardcoded\",\"mode\":\"offline\"}";

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 3 — VARIÁVEIS GLOBAIS
// ═══════════════════════════════════════════════════════════════════════════

static RtcData       rtcData;
static unsigned long lastHeartbeat    = 0;
static unsigned long bootTime         = 0;
static unsigned long lastLoopActivity = 0;
static bool          authorized       = false;
static String        chipFingerprint;

static Ticker              ledTicker;
static volatile LedState   currentLedState = LED_OFF;
static volatile bool       ledToggle       = false;

// Buffer de 128 bytes: SSID (max 32) + '|' + senha (max 63) + prefixo "ADDWIFI:" + '\0'
static char    cmdBuf[128] = {0};
static uint8_t cmdLen      = 0;

// Fallback SoftAP
static ESP8266WebServer apServer(80);
static String           pendingConfig;
static bool             configReceived = false;

// ── OLED / Rosto ──────────────────────────────────────────────────────────
#define OLED_SDA   4      // D2 no NodeMCU
#define OLED_SCL   5      // D1 no NodeMCU
#define OLED_W   128
#define OLED_H    64
#define OLED_ADDR 0x3C
#define OLED_RST  (-1)
#define EYE_Y     26      // centro vertical dos olhos
#define EYE_L_X   38      // olho esquerdo
#define EYE_R_X   90      // olho direito
#define EYE_R     12      // raio do olho aberto
#define PUP_R      5      // raio da pupila

static Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire, OLED_RST);
static bool              oledOk      = false;
static FaceState         curFace     = FACE_BOOT;
static const char*       curLabel    = "BOOT";
static bool              inBlink     = false;
static uint32_t          nextBlinkAt = 0;
static uint32_t          blinkEndAt  = 0;

// ── MPU6050 / Movimento ───────────────────────────────────────────────────
// Compartilha o barramento I2C com o OLED (SDA=D2, SCL=D1).
// AD0 do MPU ligado ao GND → endereço 0x68.
// Instale: "MPU6050_light" by rfetick — Library Manager do Arduino IDE.
#define MPU_ADDR      0x68    // AD0=GND
#define MPU_READ_MS   80UL    // período de leitura (~12 Hz)
#define SHAKE_THR     1.6f    // Δaceleração (g) para detectar shake
#define SHAKE_HOLD    700UL   // ms exibindo face surpresa pós-shake
#define TILT_DOWN     72.0f   // pitch (°) que indica ESP de cabeça pra baixo

static MPU6050   mpu(Wire);
static bool      mpuOk        = false;
static int8_t    eyePX        = 0;     // offset horizontal da pupila (pixels)
static int8_t    eyePY        = 0;     // offset vertical   da pupila (pixels)
static uint32_t  nextMpuRead  = 0;
static uint32_t  shakeUntil   = 0;    // millis() até restaurar face normal
static bool      facingDown   = false;

// ── Botão touch TTP223 ────────────────────────────────────────────────────
// TTP223 em D6 (GPIO12): saída HIGH quando tocado.
// Toque curto → overlay de info (heap / VCC / uptime) por 3 s.
// Toque longo (> 1 s) → desliga overlay e volta para a face atual.
#define TOUCH_PIN      12      // D6 no NodeMCU
#define TOUCH_DEBOUNCE 50UL    // ms de debounce
#define TOUCH_LONG_MS  1000UL  // ms para considerar toque longo
#define INFO_HOLD      3000UL  // ms mostrando overlay de info

static uint32_t touchPressAt = 0;    // millis() do início do toque
static bool     touchWasHigh = false;
static uint32_t infoUntil    = 0;    // millis() até fechar overlay info

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 4 — RTC MEMORY
// ═══════════════════════════════════════════════════════════════════════════

void rtcLoad() {
    system_rtc_mem_read(64, &rtcData, sizeof(rtcData));
    if (rtcData.magic != RTC_MAGIC) {
        rtcData.magic       = RTC_MAGIC;
        rtcData.rebootCount = 0;
        rtcData.nonce       = 0;
    }
}

void rtcSave() {
    system_rtc_mem_write(64, &rtcData, sizeof(rtcData));
}

uint32_t nextNonce() {
    rtcData.nonce++;
    rtcSave();
    return rtcData.nonce;
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 5 — LED NÃO-BLOQUEANTE (Ticker ISR)
// ═══════════════════════════════════════════════════════════════════════════

void ICACHE_RAM_ATTR ledISR() {
    static const uint8_t SOS[] = {
        1,0,1,0,1,0,        // S — 3 curtos
        1,1,0,1,1,0,1,1,0,  // O — 3 longos
        1,0,1,0,1,0,        // S — 3 curtos
        0,0,0               // pausa
    };
    static uint8_t sosIdx = 0;

    switch (currentLedState) {
        case LED_OFF:
            digitalWrite(LED_PIN, HIGH);
            break;
        case LED_ON:
            digitalWrite(LED_PIN, LOW);
            break;
        case LED_BLINK_SLOW:
        case LED_BLINK_FAST:
            ledToggle = !ledToggle;
            digitalWrite(LED_PIN, ledToggle ? LOW : HIGH);
            break;
        case LED_BLINK_SOS:
            digitalWrite(LED_PIN, SOS[sosIdx] ? LOW : HIGH);
            sosIdx = (uint8_t)((sosIdx + 1) %
                     (sizeof(SOS) / sizeof(SOS[0])));
            break;
    }
}

void setLedState(LedState state) {
    currentLedState = state;
    ledTicker.detach();
    ledToggle = false;

    switch (state) {
        case LED_OFF:        digitalWrite(LED_PIN, HIGH); break;
        case LED_ON:         digitalWrite(LED_PIN, LOW);  break;
        case LED_BLINK_SLOW: ledTicker.attach_ms(500, ledISR); break;
        case LED_BLINK_FAST: ledTicker.attach_ms(100, ledISR); break;
        case LED_BLINK_SOS:  ledTicker.attach_ms(150, ledISR); break;
    }
}

void blinkN(uint8_t n) {
    ledTicker.detach();
    for (uint8_t i = 0; i < n; i++) {
        digitalWrite(LED_PIN, LOW);  delay(150);
        digitalWrite(LED_PIN, HIGH); delay(150);
        ESP.wdtFeed();
    }
    setLedState(authorized ? LED_BLINK_SLOW : LED_OFF);
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 5B — ROSTO OLED (SSD1306 128×64)
//
// Ligações (NodeMCU / Wemos D1 Mini):
//   SDA → D2 (GPIO4)   SCL → D1 (GPIO5)   VCC → 3.3V   GND → GND
//
// Instale pelo Library Manager do Arduino IDE:
//   "Adafruit SSD1306"  +  "Adafruit GFX Library"
//
// Estados do rosto:
//   FACE_BOOT     — olhinhos de ponto   · ·   (acordando)
//   FACE_WIFI     — olhos normais       O O   (procurando Wi-Fi)
//   FACE_DOWNLOAD — olhos pra baixo     ↓ ↓   (baixando config)
//   FACE_OK       — olhos felizes       ^ ^   (autorizado!)
//   FACE_SOFTAP   — arregalados + sobrancelhas  (aguardando config)
//   FACE_ERROR    — olhos X             x x   (erro fatal)
// ═══════════════════════════════════════════════════════════════════════════

// ── Primitivas de olho ───────────────────────────────────────────────────

static void drawEyeOpen(int16_t cx, int16_t cy) {
    oled.fillCircle(cx, cy, EYE_R, WHITE);
    // Pupila segue o tilt do MPU6050 — offset limitado para não sair do olho
    static const int8_t MAX_OFF = EYE_R - PUP_R - 1;
    int16_t px = cx + constrain((int16_t)eyePX, (int16_t)(-MAX_OFF), (int16_t)(MAX_OFF));
    int16_t py = cy + constrain((int16_t)eyePY, (int16_t)(-MAX_OFF), (int16_t)(MAX_OFF));
    oled.fillCircle(px, py, PUP_R, BLACK);
}

static void drawEyeBlink(int16_t cx, int16_t cy) {
    oled.fillRoundRect(cx - EYE_R, cy - 2, EYE_R * 2, 5, 2, WHITE);
}

static void drawEyeHappy(int16_t cx, int16_t cy) {
    // Meia-lua superior preenchida — forma de ^ (olho feliz)
    for (int16_t dx = -EYE_R; dx <= EYE_R; dx++) {
        int16_t h = (int16_t)sqrt((double)(EYE_R * EYE_R - dx * dx));
        oled.drawLine(cx + dx, cy - h, cx + dx, cy, WHITE);
    }
}

static void drawEyeDead(int16_t cx, int16_t cy) {
    // Olho X — dois traços cruzados com borda dupla para grossura
    uint8_t r = EYE_R - 2;
    oled.drawLine(cx - r,     cy - r,     cx + r,     cy + r,     WHITE);
    oled.drawLine(cx - r + 1, cy - r,     cx + r,     cy + r - 1, WHITE);
    oled.drawLine(cx + r,     cy - r,     cx - r,     cy + r,     WHITE);
    oled.drawLine(cx + r - 1, cy - r,     cx - r,     cy + r - 1, WHITE);
}

static void drawEyeDot(int16_t cx, int16_t cy) {
    oled.fillCircle(cx, cy, 4, WHITE);
}

static void drawEyeDown(int16_t cx, int16_t cy) {
    // Olho olhando pra baixo: pupila deslocada
    oled.fillCircle(cx, cy, EYE_R, WHITE);
    oled.fillCircle(cx, cy + 4, PUP_R, BLACK);
}

static void drawEyeSleep(int16_t cx, int16_t cy) {
    // Olho dormindo — três linhas horizontais formando pestana caindo
    oled.drawFastHLine(cx - EYE_R,     cy,     EYE_R * 2,      WHITE);
    oled.drawFastHLine(cx - EYE_R + 2, cy + 3, EYE_R * 2 - 4,  WHITE);
    oled.drawFastHLine(cx - EYE_R + 5, cy + 5, EYE_R * 2 - 10, WHITE);
}

// ── Renderiza o rosto completo ───────────────────────────────────────────

static void renderFace(FaceState face, bool blink, const char* label) {
    oled.clearDisplay();

    switch (face) {

        case FACE_BOOT:
            // Olhinhos de ponto — acabou de acordar
            drawEyeDot(EYE_L_X, EYE_Y);
            drawEyeDot(EYE_R_X, EYE_Y);
            break;

        case FACE_WIFI:
        case FACE_IDLE:
            // Olhos normais com piscada automática
            if (blink) { drawEyeBlink(EYE_L_X, EYE_Y); drawEyeBlink(EYE_R_X, EYE_Y); }
            else        { drawEyeOpen (EYE_L_X, EYE_Y); drawEyeOpen (EYE_R_X, EYE_Y); }
            break;

        case FACE_DOWNLOAD:
            // Olhos olhando para baixo — buscando config
            if (blink) { drawEyeBlink(EYE_L_X, EYE_Y); drawEyeBlink(EYE_R_X, EYE_Y); }
            else        { drawEyeDown (EYE_L_X, EYE_Y); drawEyeDown (EYE_R_X, EYE_Y); }
            break;

        case FACE_OK:
            // Olhos felizes em arco ^ ^ — autorizado!
            if (blink) { drawEyeBlink(EYE_L_X, EYE_Y); drawEyeBlink(EYE_R_X, EYE_Y); }
            else        { drawEyeHappy(EYE_L_X, EYE_Y); drawEyeHappy(EYE_R_X, EYE_Y); }
            break;

        case FACE_SOFTAP:
            // Olhos bem abertos com sobrancelhas levantadas — "que é isso?!"
            drawEyeOpen(EYE_L_X, EYE_Y);
            drawEyeOpen(EYE_R_X, EYE_Y);
            oled.drawLine(EYE_L_X - EYE_R + 2, EYE_Y - EYE_R - 4,
                          EYE_L_X + EYE_R - 2, EYE_Y - EYE_R - 7, WHITE);
            oled.drawLine(EYE_R_X - EYE_R + 2, EYE_Y - EYE_R - 4,
                          EYE_R_X + EYE_R - 2, EYE_Y - EYE_R - 7, WHITE);
            break;

        case FACE_SLEEP:
            // Olhos dormindo — ESP virado pra baixo
            drawEyeSleep(EYE_L_X, EYE_Y);
            drawEyeSleep(EYE_R_X, EYE_Y);
            break;

        case FACE_ERROR:
        default:
            // Olhos X — algo deu muito errado
            drawEyeDead(EYE_L_X, EYE_Y);
            drawEyeDead(EYE_R_X, EYE_Y);
            break;
    }

    // Rótulo de status na parte inferior
    if (label && *label) {
        oled.setTextSize(1);
        oled.setTextColor(WHITE);
        int16_t lx = (OLED_W - (int16_t)(strlen(label) * 6)) / 2;
        oled.setCursor(lx < 0 ? 0 : lx, 53);
        oled.print(label);
    }

    // Moldura arredondada
    oled.drawRoundRect(0, 0, OLED_W, OLED_H, 4, WHITE);
    oled.display();
}

// ── Inicializa o display ─────────────────────────────────────────────────

static void oledSetup() {
    Wire.begin(OLED_SDA, OLED_SCL);
    if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) return;  // sem display — ignora
    oledOk      = true;
    nextBlinkAt = millis() + 4000UL;
    oled.setTextWrap(false);
    renderFace(FACE_BOOT, false, "BOOT");
}

// ── Troca a expressão do rosto ───────────────────────────────────────────

void setFace(FaceState face, const char* label) {
    if (!oledOk) return;
    curFace     = face;
    curLabel    = label;
    inBlink     = false;
    nextBlinkAt = millis() + 3000UL;
    renderFace(face, false, label);
}

// ── Chamada no loop() — piscada automática não-bloqueante ────────────────
// Respeita infoUntil: não pisca durante overlay de info ou shake.

void oledTick() {
    if (!oledOk) return;
    uint32_t now = millis();

    // Overlay de info ou shake: não pisca
    if (now < infoUntil || now < shakeUntil) return;

    if (!inBlink) {
        if (now >= nextBlinkAt) {
            inBlink    = true;
            blinkEndAt = now + 150UL;
            renderFace(curFace, true, curLabel);
        }
    } else {
        if (now >= blinkEndAt) {
            inBlink     = false;
            // Próxima piscada em 3-5 s com leve variação aleatória
            nextBlinkAt = now + 3000UL + (uint32_t)(ESP.getChipId() & 0x7FFUL);
            renderFace(curFace, false, curLabel);
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 5C — MPU6050 (giroscópio + acelerômetro)
//
// Compartilha o barramento I2C com o OLED — sem pinos extras além dos 4 do OLED.
// AD0 ligado ao GND → endereço I2C 0x68.
//
// Instale pelo Library Manager do Arduino IDE:
//   "MPU6050_light" by rfetick
//
// Efeitos em tempo real (~12 Hz, não-bloqueante):
//   Tilt esquerda/direita → pupila desloca na horizontal
//   Tilt frente/trás      → pupila desloca na vertical
//   Shake brusco          → face surpresa "!!" por 700 ms
//   ESP de cabeça pra baixo → face dormindo "ZzZz"
// ═══════════════════════════════════════════════════════════════════════════

static void mpuSetup() {
    byte st = mpu.begin();
    if (st != 0) return;          // sem MPU6050 ou falha I2C — ignora
    renderFace(curFace, false, "CALIBR...");
    mpu.calcOffsets();            // ~1 s de calibração (ESP deve estar em repouso)
    mpuOk = true;
    renderFace(curFace, false, curLabel);
}

void mpuTick() {
    if (!mpuOk) return;
    uint32_t now = millis();
    if (now < nextMpuRead) return;
    nextMpuRead = now + MPU_READ_MS;

    mpu.update();
    float pitch = mpu.getAngleX();   // inclinação frente/trás (graus)
    float roll  = mpu.getAngleY();   // inclinação esquerda/direita (graus)

    // Calcular novo offset de pupila
    int8_t newPX = (int8_t)constrain(roll  * 0.18f, -6.0f, 6.0f);
    int8_t newPY = (int8_t)constrain(pitch * 0.14f, -5.0f, 5.0f);
    bool pupilaMoveu = (newPX != eyePX || newPY != eyePY);
    eyePX = newPX;
    eyePY = newPY;

    // Detectar face virada pra baixo (dormindo)
    bool eraDown = facingDown;
    facingDown   = (pitch > TILT_DOWN || pitch < -TILT_DOWN);

    // Detectar shake — Δ aceleração entre duas leituras
    static float prevAX = 0.0f, prevAY = 0.0f, prevAZ = 1.0f;
    float dA = fabsf(mpu.getAccX() - prevAX)
             + fabsf(mpu.getAccY() - prevAY)
             + fabsf(mpu.getAccZ() - prevAZ);
    prevAX = mpu.getAccX();
    prevAY = mpu.getAccY();
    prevAZ = mpu.getAccZ();

    bool emShake = (now < shakeUntil);
    if (dA > SHAKE_THR && !emShake && !facingDown) {
        shakeUntil = now + SHAKE_HOLD;
        emShake    = true;
    }

    // Só redesenha se algo mudou e não está piscando nem no overlay de info
    bool mudou = pupilaMoveu || (facingDown != eraDown) || emShake;
    if (!mudou || inBlink || !oledOk) return;
    if (now < infoUntil) return;   // overlay de info tem prioridade

    if (emShake) {
        renderFace(FACE_SOFTAP, false, "!!");
    } else if (facingDown) {
        renderFace(FACE_SLEEP, false, "ZzZz");
    } else {
        renderFace(curFace, false, curLabel);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 5D — Botão touch TTP223
//
// Sensor capacitivo TTP223 em D6 (GPIO12): saída HIGH quando tocado.
//
// Toque curto (< 1 s)  → overlay de info por 3 s (heap / VCC / uptime / ID)
// Toque longo (≥ 1 s)  → fecha overlay, volta para face atual
// ═══════════════════════════════════════════════════════════════════════════

static void renderInfoScreen() {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(WHITE);

    // Cabeçalho
    oled.setCursor(18, 2);
    oled.print(F("V0RTEX DONGLE"));
    oled.drawFastHLine(0, 13, OLED_W, WHITE);

    // Heap livre
    oled.setCursor(2, 17);
    oled.print(F("Heap: "));
    oled.print(ESP.getFreeHeap());
    oled.print(F(" B"));

    // Tensão de alimentação (mV → X.XX V)
    oled.setCursor(2, 28);
    oled.print(F("VCC:  "));
    uint16_t vcc = ESP.getVcc();
    oled.print(vcc / 1000);
    oled.print('.');
    uint16_t dec = (vcc % 1000) / 10;
    if (dec < 10) oled.print('0');
    oled.print(dec);
    oled.print(F(" V"));

    // Uptime
    oled.setCursor(2, 39);
    oled.print(F("UP:   "));
    oled.print((millis() - bootTime) / 1000UL);
    oled.print(F(" s"));

    // Chip ID (primeiros 12 chars do fingerprint)
    oled.setCursor(2, 50);
    oled.print(F("ID: "));
    oled.print(chipFingerprint.substring(0, 12));

    oled.drawRoundRect(0, 0, OLED_W, OLED_H, 4, WHITE);
    oled.display();
}

static void touchSetup() {
    pinMode(TOUCH_PIN, INPUT);
}

void touchTick() {
    if (!oledOk) return;
    uint32_t now  = millis();
    bool     high = (digitalRead(TOUCH_PIN) == HIGH);

    if (high && !touchWasHigh) {
        // Borda de subida — registra início do toque
        touchPressAt = now;
        touchWasHigh = true;
    } else if (!high && touchWasHigh) {
        // Borda de descida — processa duração
        uint32_t dur = now - touchPressAt;
        touchWasHigh = false;

        if (dur >= TOUCH_DEBOUNCE) {
            if (dur < TOUCH_LONG_MS) {
                // Toque curto → abre overlay de info
                infoUntil = now + INFO_HOLD;
                renderInfoScreen();
            } else {
                // Toque longo → fecha overlay
                infoUntil = 0;
                renderFace(curFace, false, curLabel);
            }
        }
    }

    // Atualiza overlay de info periodicamente enquanto ativo
    if (now < infoUntil && !inBlink && (now % 1000UL < MPU_READ_MS)) {
        renderInfoScreen();
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 6 — FRAMES JSON SERIAIS DE SAÍDA
// ═══════════════════════════════════════════════════════════════════════════

void sendAuthorization(const String& payload) {
    Serial.print(F("{\"status\":\"AUTHORIZED\","
                   "\"action\":\"BOOT_LINUX\","
                   "\"payload\":\""));
    Serial.print(payload);
    Serial.print(F("\",\"device_id\":\""));
    Serial.print(chipFingerprint);
    Serial.print(F("\",\"reboot_count\":"));
    Serial.print(rtcData.rebootCount);
    Serial.print(F(",\"nonce\":"));
    Serial.print(nextNonce());
    Serial.println(F("}"));
}

void sendHeartbeat() {
    Serial.print(F("{\"status\":\"HEARTBEAT\",\"time\":"));
    Serial.print(millis());
    Serial.print(F(",\"uptime\":"));
    Serial.print((millis() - bootTime) / 1000UL);
    Serial.print(F(",\"heap\":"));
    Serial.print(ESP.getFreeHeap());
    Serial.print(F(",\"heap_frag\":"));
    Serial.print(ESP.getHeapFragmentation());
    Serial.print(F(",\"vcc\":"));
    Serial.print(ESP.getVcc());
    Serial.print(F(",\"device_id\":\""));
    Serial.print(chipFingerprint);
    Serial.print(F("\",\"nonce\":"));
    Serial.print(nextNonce());
    Serial.println(F("}"));
}

void sendError(const char* code, const char* msg) {
    Serial.print(F("{\"status\":\"ERROR\",\"code\":\""));
    Serial.print(code);
    Serial.print(F("\",\"msg\":\""));
    Serial.print(msg);
    Serial.print(F("\",\"device_id\":\""));
    Serial.print(chipFingerprint);
    Serial.print(F("\",\"nonce\":"));
    Serial.print(nextNonce());
    Serial.println(F("}"));
}

void sendCommandAck(const char* cmd, const char* result) {
    Serial.print(F("{\"status\":\"ACK\",\"cmd\":\""));
    Serial.print(cmd);
    Serial.print(F("\",\"result\":\""));
    Serial.print(result);
    Serial.print(F("\",\"nonce\":"));
    Serial.print(nextNonce());
    Serial.println(F("}"));
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 7 — FINGERPRINT DE HARDWARE
// ═══════════════════════════════════════════════════════════════════════════

String buildFingerprint() {
    uint32_t chipId = ESP.getChipId();
    uint8_t  mac[6];
    WiFi.macAddress(mac);

    char buf[32];
    snprintf(buf, sizeof(buf),
             "%08X:%02X:%02X:%02X:%02X:%02X:%02X",
             (unsigned)chipId,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    return (strlen(DONGLE_ID) > 0)
        ? String(DONGLE_ID) + ":" + String(buf)
        : String(buf);
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 8 — CACHE LITTLEFS
// ═══════════════════════════════════════════════════════════════════════════

bool cacheLoad(String& out) {
    if (!LittleFS.exists(CACHE_FILE)) return false;
    File f = LittleFS.open(CACHE_FILE, "r");
    if (!f) return false;
    out = f.readString();
    f.close();
    return (out.length() > 0);
}

void cacheSave(const String& data) {
    File f = LittleFS.open(CACHE_FILE, "w");
    if (!f) return;
    f.print(data);
    f.close();
}

void cacheClear() {
    LittleFS.remove(CACHE_FILE);
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 8D — REDE WI-FI EXTRA (persistida no LittleFS via comando ADDWIFI)
//
// Formato do arquivo /wifi_extra.cfg:
//   linha 1: SSID
//   linha 2: senha
//
// wifiExtraSave(ssid, pass) — grava no LittleFS
// wifiExtraLoad(ssid, pass) — lê do LittleFS; retorna false se não existir
// wifiExtraClear()          — remove o arquivo
// ═══════════════════════════════════════════════════════════════════════════

bool wifiExtraLoad(String& ssid, String& pass) {
    if (!LittleFS.exists(WIFI_EX_FILE)) return false;
    File f = LittleFS.open(WIFI_EX_FILE, "r");
    if (!f) return false;
    ssid = f.readStringUntil('\n');
    pass = f.readStringUntil('\n');
    f.close();
    ssid.trim();
    pass.trim();
    return (ssid.length() > 0);
}

void wifiExtraSave(const String& ssid, const String& pass) {
    File f = LittleFS.open(WIFI_EX_FILE, "w");
    if (!f) return;
    f.println(ssid);
    f.println(pass);
    f.close();
}

void wifiExtraClear() {
    LittleFS.remove(WIFI_EX_FILE);
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 8A — EXTRAÇÃO DE CAMPO STRING DE JSON SIMPLES
// Sem ArduinoJson: busca literal de "key":"value" na string JSON.
// Retorna "" se a chave não existir.
// ═══════════════════════════════════════════════════════════════════════════

String extractJsonString(const String& json, const char* key) {
    String needle = String('"') + key + "\":\"";
    int idx = json.indexOf(needle);
    if (idx < 0) return "";
    idx += (int)needle.length();
    int end = json.indexOf('"', idx);
    if (end < 0) return "";
    return json.substring(idx, end);
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 8B — SHA-256 DE ARQUIVO EM CHUNKS (sem estourar a RAM)
//
// Usa br_sha256_context do BearSSL (já linkado pelo WiFiClientSecureBearSSL).
// Lê o arquivo em blocos de SHA256_CHUNK_BYTES para manter o consumo de heap
// abaixo de ~300 B extras além da estrutura br_sha256_context (~96 B).
// Retorna string hexadecimal de 64 chars (minúsculas) ou "" em caso de erro.
// ═══════════════════════════════════════════════════════════════════════════

static const size_t SHA256_CHUNK_BYTES = 256;  // 256 B → seguro p/ ~30 KB heap livre

String sha256File(const String& path) {
    File f = LittleFS.open(path, "r");
    if (!f) return "";

    br_sha256_context ctx;
    br_sha256_init(&ctx);

    static uint8_t chunk[SHA256_CHUNK_BYTES];  // static: não ocupa stack
    while (f.available()) {
        size_t n = f.read(chunk, sizeof(chunk));
        if (n > 0) br_sha256_update(&ctx, chunk, n);
        ESP.wdtFeed();  // evita reset do WDT em arquivos grandes
    }
    f.close();

    uint8_t digest[32];
    br_sha256_out(&ctx, digest);

    char hex[65];
    for (uint8_t i = 0; i < 32; i++) {
        snprintf(hex + i * 2, 3, "%02x", digest[i]);
    }
    hex[64] = '\0';
    return String(hex);
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 8C — VARREDURA RECURSIVA DO LITTLEFS COM COMPARAÇÃO SHA-256
//
// scanDirForHash() — percorre um diretório recursivamente.
//   • Para cada arquivo: computa SHA-256 em chunks e compara com targetHash.
//   • Emite um frame JSON por arquivo examinado (status FILE_MATCH ou FILE_SCAN).
//   • Para na primeira coincidência (found = true).
//
// sha256ScanFS() — ponto de entrada público: inicia em "/" e reporta resultado.
// ═══════════════════════════════════════════════════════════════════════════

static void scanDirForHash(const String& dirPath,
                           const String& targetHash,
                           bool&         found,
                           String&       foundPath) {
    if (found) return;  // já achou — não continua

    Dir dir = LittleFS.openDir(dirPath);
    while (dir.next() && !found) {
        ESP.wdtFeed();

        // Monta o caminho completo evitando barra dupla
        String entryPath = (dirPath == "/")
                           ? String("/") + dir.fileName()
                           : dirPath + "/" + dir.fileName();

        if (dir.isDirectory()) {
            scanDirForHash(entryPath, targetHash, found, foundPath);
        } else {
            String hash = sha256File(entryPath);

            // Frame JSON por arquivo
            Serial.print(F("{\"status\":\"FILE_SCAN\",\"path\":\""));
            Serial.print(entryPath);
            Serial.print(F("\",\"sha256\":\""));
            Serial.print(hash);
            Serial.print(F("\",\"size\":"));
            Serial.print(dir.fileSize());
            Serial.println(F("}"));

            if (hash.length() == 64 && hash.equalsIgnoreCase(targetHash)) {
                found     = true;
                foundPath = entryPath;
            }
        }
    }
}

/**
 * sha256ScanFS(targetHash)
 *
 * Varre recursivamente todo o LittleFS procurando um arquivo cujo
 * SHA-256 coincida com targetHash (case-insensitive).
 *
 * Emite frames JSON durante a varredura e um frame SCAN_RESULT ao final.
 * Retorna true se o arquivo foi encontrado, false caso contrário.
 */
bool sha256ScanFS(const String& targetHash) {
    if (targetHash.length() != 64) {
        sendError("SHA256_SCAN", "target hash must be 64 hex chars");
        return false;
    }

    Serial.print(F("{\"status\":\"SCAN_START\",\"target_sha256\":\""));
    Serial.print(targetHash);
    Serial.println(F("\"}"));

    bool   found     = false;
    String foundPath = "";

    scanDirForHash("/", targetHash, found, foundPath);

    // Frame de resultado final
    Serial.print(F("{\"status\":\"SCAN_RESULT\",\"found\":"));
    Serial.print(found ? F("true") : F("false"));
    if (found) {
        Serial.print(F(",\"path\":\""));
        Serial.print(foundPath);
        Serial.print('"');
    }
    Serial.print(F(",\"target_sha256\":\""));
    Serial.print(targetHash);
    Serial.println(F("\"}"));

    return found;
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 9 — WI-FI MULTI-SSID COM EXPONENTIAL BACKOFF
// ═══════════════════════════════════════════════════════════════════════════

bool trySingleNetwork(const char* ssid, const char* pass) {
    WiFi.begin(ssid, pass);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (millis() - start > WIFI_TIMEOUT_MS) {
            WiFi.disconnect(false);
            return false;
        }
        ESP.wdtFeed();
        delay(200);
    }
    return true;
}

bool connectWiFiMulti() {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.persistent(false);

    // Tenta primeiro a rede salva dinamicamente via ADDWIFI (prioridade máxima)
    {
        String exSsid, exPass;
        if (wifiExtraLoad(exSsid, exPass)) {
            Serial.print(F("{\"status\":\"INFO\",\"msg\":\"TRYING_EXTRA_WIFI\",\"ssid\":\""));
            Serial.print(exSsid);
            Serial.println(F("\"}"));
            if (trySingleNetwork(exSsid.c_str(), exPass.c_str())) return true;
            ESP.wdtFeed();
        }
    }

    // Percorre as redes hardcoded com exponential backoff
    for (uint8_t round = 0; round < MAX_WIFI_ROUNDS; round++) {
        for (uint8_t i = 0; i < WIFI_LIST_COUNT; i++) {
            if (trySingleNetwork(WIFI_LIST[i].ssid, WIFI_LIST[i].pass))
                return true;
            ESP.wdtFeed();
        }
        unsigned long end = millis() + (3000UL << round);  // 3s → 6s → 12s
        while (millis() < end) { ESP.wdtFeed(); delay(100); }
    }
    return false;
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 10 — DOWNLOAD COM RETRY E BACKOFF
// ═══════════════════════════════════════════════════════════════════════════

void stripWhitespace(String& s) {
    String out;
    out.reserve(s.length());
    for (unsigned int i = 0; i < s.length(); i++) {
        char c = s.charAt(i);
        if (c > ' ' && c <= '~') out += c;
    }
    s = out;
}

String httpGetOnce() {
    BearSSL::WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    http.setTimeout(HTTP_TIMEOUT_MS);
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

    String result;
    if (!http.begin(client, CONFIG_URL)) return result;

    if (http.GET() == HTTP_CODE_OK) {
        result = http.getString();
        if (result.length() > MAX_PAYLOAD)
            result = result.substring(0, MAX_PAYLOAD);
        stripWhitespace(result);
    }
    http.end();
    return result;
}

String downloadConfigWithRetry() {
    unsigned long backoff = HTTP_RETRY_BASE_MS;

    for (uint8_t attempt = 1; attempt <= HTTP_MAX_RETRIES; attempt++) {
        String result = httpGetOnce();
        if (result.length() > 0) {
            cacheSave(result);
            return result;
        }
        if (attempt < HTTP_MAX_RETRIES) {
            unsigned long end = millis() + backoff;
            while (millis() < end) { ESP.wdtFeed(); delay(100); }
            backoff *= 2;
        }
    }

    String cached;
    if (cacheLoad(cached)) {
        Serial.println(F("{\"status\":\"INFO\",\"msg\":\"USING_CACHED_CONFIG\"}"));
        return cached;
    }
    return "";
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 11 — PROTOCOLO SERIAL BIDIRECIONAL
// Comandos recebidos do Android (terminados com '\n'):
//
//   PING                      → ACK PONG
//   STATUS                    → JSON com heap, uptime, vcc, etc.
//   RESET                     → reinicia o ESP8266
//   REVOKE                    → apaga cache LittleFS e reinicia
//   BLINK:<n>                 → pisca LED n vezes (1-20)
//   SCAN:<sha256_64hex>       → varre LittleFS e compara SHA-256 de cada arquivo
//   ADDWIFI:<ssid>|<senha>    → salva rede Wi-Fi no LittleFS (prioridade máxima no boot)
//   DELWIFI                   → remove rede Wi-Fi salva
// ═══════════════════════════════════════════════════════════════════════════

void processCommand(const char* cmd) {
    if (strcmp(cmd, "PING") == 0) {
        sendCommandAck("PING", "PONG");

    } else if (strcmp(cmd, "STATUS") == 0) {
        Serial.print(F("{\"status\":\"ACK\",\"cmd\":\"STATUS\","
                       "\"authorized\":"));
        Serial.print(authorized ? F("true") : F("false"));
        Serial.print(F(",\"heap\":"));        Serial.print(ESP.getFreeHeap());
        Serial.print(F(",\"heap_frag\":"));   Serial.print(ESP.getHeapFragmentation());
        Serial.print(F(",\"uptime\":"));      Serial.print((millis()-bootTime)/1000UL);
        Serial.print(F(",\"reboot_count\":")); Serial.print(rtcData.rebootCount);
        Serial.print(F(",\"vcc\":"));         Serial.print(ESP.getVcc());
        Serial.print(F(",\"device_id\":\""));  Serial.print(chipFingerprint);
        Serial.print(F("\",\"nonce\":"));     Serial.print(nextNonce());
        Serial.println(F("}"));

    } else if (strcmp(cmd, "RESET") == 0) {
        sendCommandAck("RESET", "RESTARTING");
        delay(100);
        ESP.restart();

    } else if (strcmp(cmd, "REVOKE") == 0) {
        cacheClear();
        sendCommandAck("REVOKE", "CACHE_CLEARED_RESTARTING");
        delay(100);
        ESP.restart();

    } else if (strncmp(cmd, "BLINK:", 6) == 0) {
        uint8_t n = (uint8_t)atoi(cmd + 6);
        if (n == 0 || n > 20) n = 3;
        blinkN(n);
        sendCommandAck("BLINK", "DONE");

    } else if (strncmp(cmd, "SCAN:", 5) == 0) {
        // Comando: SCAN:<sha256_hex_64chars>
        // Varre todo o LittleFS em busca do arquivo cujo SHA-256 coincida.
        String targetHash = String(cmd + 5);
        targetHash.trim();
        sha256ScanFS(targetHash);

    } else if (strncmp(cmd, "ADDWIFI:", 8) == 0) {
        // Comando: ADDWIFI:<ssid>|<senha>
        // Salva a rede no LittleFS — será tentada com prioridade máxima no próximo boot.
        // O separador '|' é usado para distinguir SSID de senha (evita conflito com ':').
        const char* payload = cmd + 8;
        const char* sep     = strchr(payload, '|');
        if (sep == nullptr || sep == payload) {
            sendError("ADDWIFI", "formato invalido — use ADDWIFI:<ssid>|<senha>");
        } else {
            String ssid = String(payload).substring(0, (int)(sep - payload));
            String pass = String(sep + 1);
            ssid.trim();
            pass.trim();
            if (ssid.length() == 0 || ssid.length() > 32) {
                sendError("ADDWIFI", "SSID invalido (1-32 chars)");
            } else if (pass.length() > 63) {
                sendError("ADDWIFI", "senha muito longa (max 63 chars)");
            } else {
                wifiExtraSave(ssid, pass);
                Serial.print(F("{\"status\":\"ACK\",\"cmd\":\"ADDWIFI\","
                               "\"result\":\"SAVED\",\"ssid\":\""));
                Serial.print(ssid);
                Serial.print(F("\",\"nonce\":"));
                Serial.print(nextNonce());
                Serial.println(F("}"));
            }
        }

    } else if (strcmp(cmd, "DELWIFI") == 0) {
        // Remove a rede extra salva no LittleFS
        wifiExtraClear();
        sendCommandAck("DELWIFI", "EXTRA_WIFI_REMOVED");

    } else {
        sendError("UNKNOWN_CMD", cmd);
    }
}

void readSerialCommands() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (cmdLen > 0) {
                cmdBuf[cmdLen] = '\0';
                processCommand(cmdBuf);
                cmdLen = 0;
                memset(cmdBuf, 0, sizeof(cmdBuf));
            }
        } else if (cmdLen < (uint8_t)(sizeof(cmdBuf) - 1)) {
            cmdBuf[cmdLen++] = c;
        } else {
            cmdLen = 0;
            memset(cmdBuf, 0, sizeof(cmdBuf));
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 12 — WATCHDOG DE SOFTWARE
// ═══════════════════════════════════════════════════════════════════════════

void softWdtFeed() {
    lastLoopActivity = millis();
    ESP.wdtFeed();
}

void softWdtCheck() {
    if (millis() - lastLoopActivity > SOFT_WDT_TIMEOUT_MS) {
        sendError("SOFT_WDT", "LOOP_HANG_RESTART");
        delay(50);
        ESP.restart();
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// BLOCO 13 — MODO FALLBACK: SoftAP + Cache + Hardcoded
// Hierarquia: 1) Cache LittleFS → 2) POST /config no SoftAP → 3) Hardcoded
// ═══════════════════════════════════════════════════════════════════════════

void handleApRoot() {
    apServer.send(200, "application/json",
        F("{\"status\":\"V0RTEX_DONGLE\","
          "\"msg\":\"POST /config com payload JSON para configurar\","
          "\"timeout_s\":60}"));
}

void handleApConfig() {
    String body = apServer.arg("plain");
    stripWhitespace(body);
    if (body.length() > 0 && body.length() <= MAX_PAYLOAD) {
        pendingConfig  = body;
        configReceived = true;
        cacheSave(pendingConfig);
        apServer.send(200, "application/json",
            F("{\"status\":\"OK\",\"msg\":\"Config aceito e salvo no cache\"}"));
    } else {
        apServer.send(400, "application/json",
            F("{\"error\":\"Payload invalido ou vazio\"}"));
    }
}

/**
 * startFallbackAP()
 * Chamada quando todos os Wi-Fi da lista falham.
 * Retorna um config JSON por uma das três vias abaixo:
 *   1) Cache LittleFS (sessão anterior)      — mais rápido
 *   2) Config enviado via POST /config no AP  — interativo
 *   3) FALLBACK_CONFIG hardcoded no firmware  — último recurso
 */
String startFallbackAP() {
    // ── Prioridade 1: cache salvo de sessão anterior ──────────────────────
    String cached;
    if (cacheLoad(cached)) {
        Serial.println(F("{\"status\":\"INFO\",\"msg\":\"WIFI_FAIL_USING_CACHE\"}"));
        return cached;
    }

    // ── Prioridade 2: SoftAP — aguarda POST /config por AP_WAIT_MS ms ─────
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    setFace(FACE_SOFTAP, "HOTSPOT");
    IPAddress apIP = WiFi.softAPIP();

    Serial.print(F("{\"status\":\"INFO\",\"msg\":\"SOFTAP_STARTED\","
                   "\"ssid\":\""));
    Serial.print(AP_SSID);
    Serial.print(F("\",\"ip\":\""));
    Serial.print(apIP.toString());
    Serial.print(F("\",\"pass\":\""));
    Serial.print(AP_PASS);
    Serial.println(F("\",\"wait_s\":60}"));

    setLedState(LED_BLINK_SOS);

    configReceived = false;
    pendingConfig  = "";

    apServer.on("/",       HTTP_GET,  handleApRoot);
    apServer.on("/config", HTTP_POST, handleApConfig);
    apServer.begin();

    unsigned long apStart = millis();
    while (!configReceived && (millis() - apStart < AP_WAIT_MS)) {
        apServer.handleClient();
        ESP.wdtFeed();
        delay(10);
    }

    apServer.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);

    if (configReceived && pendingConfig.length() > 0) {
        Serial.println(F("{\"status\":\"INFO\",\"msg\":\"USING_POSTED_CONFIG\"}"));
        return pendingConfig;
    }

    // ── Prioridade 3: config hardcoded embutido no firmware ───────────────
    Serial.println(F("{\"status\":\"INFO\",\"msg\":\"USING_HARDCODED_FALLBACK\"}"));
    return String(FALLBACK_CONFIG);
}

// ═══════════════════════════════════════════════════════════════════════════
// SETUP
// ═══════════════════════════════════════════════════════════════════════════

void setup() {
    Serial.begin(115200);
    delay(50);

    pinMode(LED_PIN, OUTPUT);
    setLedState(LED_BLINK_FAST);

    rtcLoad();
    rtcData.rebootCount++;
    rtcSave();

    if (!LittleFS.begin()) { LittleFS.format(); LittleFS.begin(); }

    bootTime         = millis();
    lastLoopActivity = millis();

    WiFi.mode(WIFI_STA);
    chipFingerprint = buildFingerprint();

    Serial.print(F("{\"status\":\"BOOTING\",\"fw_version\":\"2.0\","
                   "\"device_id\":\""));
    Serial.print(chipFingerprint);
    Serial.print(F("\",\"reboot_count\":"));
    Serial.print(rtcData.rebootCount);
    Serial.println(F("}"));

    oledSetup();                        // inicializa display — já exibe FACE_BOOT
    mpuSetup();                         // calibra MPU6050 (~1 s) — ignora se ausente
    touchSetup();                       // configura pino do TTP223
    softWdtFeed();

    // ── Wi-Fi ──────────────────────────────────────────────────────────────
    setLedState(LED_BLINK_SLOW);
    setFace(FACE_WIFI, "WIFI...");

    if (!connectWiFiMulti()) {
        setLedState(LED_BLINK_SOS);
        setFace(FACE_ERROR, "SEM WIFI");
        sendError("WIFI_FAIL", "All networks failed — entering fallback mode");
        softWdtFeed();

        // Cascata de fallback: cache → SoftAP POST → hardcoded
        String fallbackCfg = startFallbackAP();
        if (fallbackCfg.length() == 0) {
            sendError("CONFIG_FAIL", "No config available — restarting in 30s");
            for (int i = 0; i < 300; i++) { ESP.wdtFeed(); delay(100); }
            ESP.restart();
        }

        softWdtFeed();
        sendAuthorization(fallbackCfg);
        setFace(FACE_OK, "V0RTEX OS");
        authorized    = true;
        lastHeartbeat = millis();
        setLedState(LED_BLINK_SLOW);
        return;  // pula download normal e entra direto no loop()
    }

    softWdtFeed();

    // ── Download ───────────────────────────────────────────────────────────
    setLedState(LED_BLINK_FAST);
    setFace(FACE_DOWNLOAD, "CONFIG...");

    String cfg = downloadConfigWithRetry();
    if (cfg.length() == 0) {
        setLedState(LED_BLINK_SOS);
        setFace(FACE_ERROR, "ERRO CFG");
        sendError("CONFIG_FAIL", "Download failed and no cache — restarting in 30s");
        for (int i = 0; i < 300; i++) { ESP.wdtFeed(); delay(100); }
        ESP.restart();
    }

    softWdtFeed();

    // ── SHA-256 scan automático (se config contém "target_sha256") ─────────
    {
        String targetHash = extractJsonString(cfg, "target_sha256");
        if (targetHash.length() == 64) {
            softWdtFeed();
            sha256ScanFS(targetHash);
            softWdtFeed();
        }
    }

    // ── Autorização ────────────────────────────────────────────────────────
    sendAuthorization(cfg);
    setFace(FACE_OK, "V0RTEX OS");
    authorized = true;

    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    setLedState(LED_BLINK_SLOW);
    lastHeartbeat = millis();
}

// ═══════════════════════════════════════════════════════════════════════════
// LOOP
// ═══════════════════════════════════════════════════════════════════════════

void loop() {
    softWdtFeed();
    readSerialCommands();

    if (millis() - lastHeartbeat >= HEARTBEAT_MS) {
        lastHeartbeat = millis();
        sendHeartbeat();
    }

    oledTick();
    mpuTick();
    touchTick();
    softWdtCheck();
    yield();
}
