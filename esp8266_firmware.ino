TTP_CODE_OK) {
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
//   PING, STATUS, RESET, REVOKE, BLINK:<n>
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

    softWdtFeed();

    // ── Wi-Fi ──────────────────────────────────────────────────────────────
    setLedState(LED_BLINK_SLOW);

    if (!connectWiFiMulti()) {
        setLedState(LED_BLINK_SOS);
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
        authorized    = true;
        lastHeartbeat = millis();
        setLedState(LED_BLINK_SLOW);
        return;  // pula download normal e entra direto no loop()
    }

    softWdtFeed();

    // ── Download ───────────────────────────────────────────────────────────
    setLedState(LED_BLINK_FAST);

    String cfg = downloadConfigWithRetry();
    if (cfg.length() == 0) {
        setLedState(LED_BLINK_SOS);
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

    softWdtCheck();
    yield();
}
