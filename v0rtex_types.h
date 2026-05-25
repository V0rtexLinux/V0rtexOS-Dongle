#pragma once
/**
 * v0rtex_types.h — Tipos compartilhados do firmware V0rtexOS Dongle
 *
 * IMPORTANTE: Este arquivo existe porque o Arduino IDE auto-gera protótipos
 * de funções APÓS os #includes mas ANTES de qualquer código inline.
 * Se enum LedState ficar no .ino, o protótipo de setLedState(LedState)
 * é inserido antes da definição do enum → erro de compilação.
 * Colocando os tipos num .h incluído, eles já estão visíveis quando o
 * IDE insere os protótipos.
 */

// ── Estado do LED ──────────────────────────────────────────────────────────
// Cada valor corresponde a um padrão de pisca diferente (ver ledISR()).
enum LedState : uint8_t {
    LED_OFF         = 0,  // apagado
    LED_BLINK_SLOW  = 1,  // 1 pisca/s  — conectando Wi-Fi / heartbeat
    LED_BLINK_FAST  = 2,  // 5 piscas/s — baixando config
    LED_BLINK_SOS   = 3,  // padrão SOS — erro fatal
    LED_ON          = 4   // fixo aceso — autorizado
};

// ── Estado do rosto OLED ──────────────────────────────────────────────────
// Cada valor corresponde a uma expressão diferente desenhada na tela.
enum FaceState : uint8_t {
    FACE_BOOT     = 0,  // olhinhos de ponto  · ·  — acordando
    FACE_WIFI     = 1,  // olhos normais  O O  — procurando Wi-Fi
    FACE_DOWNLOAD = 2,  // olhos olhando pra baixo — baixando config
    FACE_OK       = 3,  // olhos felizes  ^ ^  — autorizado!
    FACE_SOFTAP   = 4,  // olhos arregalados + sobrancelhas — esperando config
    FACE_ERROR    = 5,  // olhos X  x x  — erro fatal
    FACE_IDLE     = 6,  // igual FACE_WIFI mas em heartbeat normal
    FACE_SLEEP    = 7,  // olhos fechados com pestana — ESP de cabeça pra baixo
};

// ── Credencial de uma rede Wi-Fi ───────────────────────────────────────────
struct WifiCredential {
    const char* ssid;
    const char* pass;
};

// ── Layout da RTC memory ───────────────────────────────────────────────────
// Sobrevive a ESP.restart() mas é zerada ao cortar a alimentação.
struct RtcData {
    uint32_t magic;        // assinatura de validade (0xDEADBEEF)
    uint32_t rebootCount;  // resets de software desde a última ligada
    uint32_t nonce;        // contador anti-replay incremental
};
