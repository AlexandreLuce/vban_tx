/*
 * Émetteur VBAN 96 kHz (SAMPLE_RATE) / 24 bits (VBAN_BITS) stéréo : ESP32-S3 N16R8 + W5500 + WM8782S (ESP-IDF 5.5)
 * Réseau : Ethernet prioritaire -> Wi-Fi STA -> point d'accès de configuration
 *
 * Préparation du projet :
 *   idf.py set-target esp32s3
 *   idf.py add-dependency "espressif/mdns"
 *   Options requises : voir sdkconfig.defaults (W5500, FREERTOS_HZ=1000, PSRAM octale, -O2...)
 *   Partitions : partitions.csv (deux emplacements OTA de 4 Mo)
 *   Mise à jour : page web -> envoyer build/vban_tx.bin (augmenter PROJECT_VER dans CMakeLists.txt)
 *   Page web protégée : admin / vban-admin par défaut ; bouton BOOT 5 s = retour à ce mot de passe
 *
 * GPIO réservés sur le N16R8 : 26 à 32 (flash), 33 à 37 (PSRAM octale), 19-20 (USB)
 * LED RGB intégrée de la DevKitC-1 (GPIO48 sur la v1.0) : état complet, code couleur en section 6 et sur
 * la page web, qui permet aussi de l'éteindre
 *
 * Carte ADC WM8782S (connecteur 24.576MHz / MCLK / BICK / DATA / LRCK / DGND / GND / VCC) :
 *   24.576MHz -> MCLK de la même carte (fil court) ET -> GPIO4 de l'ESP32
 *   BICK      -> GPIO5      LRCK -> GPIO6      DATA -> GPIO7
 *   DGND, GND -> GND de l'ESP32 (les deux, sur des broches GND voisines)
 *   VCC       -> 5V si la carte porte un régulateur, sinon 3V3 (voir la carte ; jamais 5 V sans régulateur)
 *
 * Masses, filtrage, découplage :
 *   - Ne PAS séparer DGND et GND (ni résistance, ni ferrite entre elles) : la fiche technique demande de
 *     relier AGND et DGND au plus près du WM8782 (écart toujours < 0,3 V), ce que la carte fait en général.
 *     Vérifier au multimètre (carte hors tension) : continuité DGND-GND = déjà reliées, il suffit de
 *     les mener toutes deux au GND de l'ESP32 ; sinon c'est le GND de l'ESP32 qui fait la jonction.
 *     Couper la masse forcerait le retour des horloges à passer par l'entrée audio : plus de bruit.
 *   - Faire courir DGND le long de BICK, LRCK, DATA et 24.576MHz (chemin de retour, petite boucle).
 *   - Fils courts (< 10 cm), torsadés avec une masse si possible.
 *   - Résistance série de 33 à 100 ohms sur 24.576MHz, BICK, LRCK et DATA, placée côté émetteur du
 *     signal : carte ADC pour 24.576MHz et DATA, et pour BICK/LRCK si le WM8782S est maître (côté
 *     ESP32 s'il est esclave) ; moins de suroscillations et de rayonnement.
 *   - AUCUN condensateur sur les lignes d'horloge : fronts arrondis = gigue.
 *   - Alimentation VCC : perle de ferrite (ou 4,7 à 10 ohms) en série, puis 47-100 uF + 100 nF côté
 *     carte ADC, contre le bruit du 5 V USB et les appels de courant du Wi-Fi et du W5500 (avec une
 *     résistance, garder assez de tension pour le régulateur de la carte).
 *   - Découplage du WM8782 (VMID, AVDD, DVDD : 10 uF + 100 nF au plus près) : normalement sur la carte.
 *   - Masse de la source audio : sur la masse de l'entrée de la carte, pas sur l'ESP32. Ronflement
 *     50 Hz = boucle de masse source / PC / USB : alimentation séparée ou isolateur USB.
 *   - Ethernet de préférence au Wi-Fi : les rafales d'émission Wi-Fi bruitent l'alimentation.
 *
 * Horloge : toujours l'oscillateur à quartz 24,576 MHz de la carte (la PLL de l'ESP32-S3 ne peut produire
 * 24,576 MHz que par division fractionnaire, avec quelques ns de gigue). Au démarrage, le programme
 * regarde LRCK pour savoir comment la carte est configurée (broche M/S fixée sur la carte) :
 *   LRCK présent -> WM8782S maître : l'ESP32 reçoit BICK et LRCK (meilleur cas).
 *   LRCK absent  -> WM8782S esclave : l'ESP32 reçoit le quartz sur GPIO4 et en tire BICK et LRCK par
 *                   division entière, donc sans gigue ajoutée et toujours synchrones de MCLK.
 * Réglages fixés sur la carte, à vérifier (fiche technique : FORMAT et IWL en l'air = I2S 24 bits ;
 * FSAMPEN = 1, broche 8 à DVDD, pour 96 kHz).
 * Filtre passe-haut numérique toujours actif dans le WM8782S : pas de composante continue en sortie.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include <ctype.h>
#include <errno.h>
#include <sys/param.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2s_std.h"
#include "driver/rmt_tx.h"
#include "lwip/sockets.h"
#include "mbedtls/base64.h"
#include "mdns.h"

static const char *TAG = "VBAN_APP";

// ============================================================================
// 1. MATÉRIEL & PARAMÈTRES
// ============================================================================
#define ETH_SPI_HOST        SPI2_HOST
#define ETH_MISO_IO         GPIO_NUM_13
#define ETH_MOSI_IO         GPIO_NUM_11
#define ETH_SCLK_IO         GPIO_NUM_12
#define ETH_CS_IO           GPIO_NUM_10
#define ETH_INT_IO          GPIO_NUM_14
#define ETH_RST_IO          GPIO_NUM_9

#define I2S_MCLK_IO         GPIO_NUM_4      // ENTRÉE : quartz 24,576 MHz de la carte ADC (jamais en sortie)
#define I2S_BCLK_IO         GPIO_NUM_5      // BICK
#define I2S_WS_IO           GPIO_NUM_6      // LRCK
#define I2S_DIN_IO          GPIO_NUM_7      // DATA
#define ADC_XTAL_HZ         24576000        // oscillateur de la carte ADC

// 96000 (conseillé) ; 192000 possible (FSAMPEN en l'air sur la carte, débit doublé : Ethernet conseillé) ;
// 48000 seulement si la carte est en esclave (MCLK = 512 fs)
#define SAMPLE_RATE         96000

// Résolution transmise : 24 (qualité intégrale du WM8782S, ~4,8 Mbit/s à 96 kHz) ou 16 (débit réduit d'un
// tiers, pour un Wi-Fi faible ou un récepteur limité au 16 bits)
#define VBAN_BITS           24

// Index VBAN de la fréquence (table de la spécification : 6000, 12000, 24000, 48000, 96000, 192000...)
#if SAMPLE_RATE == 48000
#define VBAN_SR_INDEX       3
#define SR_LABEL            "48"
#elif SAMPLE_RATE == 96000
#define VBAN_SR_INDEX       4
#define SR_LABEL            "96"
#elif SAMPLE_RATE == 192000
#define VBAN_SR_INDEX       5
#define SR_LABEL            "192"
#else
#error "SAMPLE_RATE : 48000, 96000 ou 192000 uniquement (WM8782S + VBAN)"
#endif

// Paquets VBAN : 1436 octets de données au plus. 24 bits stéréo = 6 octets par trame : 192 trames
// (1152 octets, 500 paquets/s à 96 kHz). 16 bits : 256 trames, le maximum de VBAN.
#if VBAN_BITS == 24
#define VBAN_FMT_BIT        0x02            // VBAN_DATATYPE_INT24
#define SAMPLES_PER_PACKET  192
#define BITS_LABEL          "24"
#elif VBAN_BITS == 16
#define VBAN_FMT_BIT        0x01            // VBAN_DATATYPE_INT16
#define SAMPLES_PER_PACKET  256
#define BITS_LABEL          "16"
#else
#error "VBAN_BITS : 16 ou 24"
#endif
#define BYTES_PER_SAMPLE    (VBAN_BITS / 8)

// WM8782S esclave uniquement : il interdit un front descendant de BCLK trop proche d'un front de MCLK
// (fiche technique, tableau 4 / WTR0444). En cas de craquements ou de bruit dans ce mode, passer à 1 :
// l'ESP32 cadence alors BCLK sur l'autre front du quartz (décalage d'une demi-période, ~20 ns).
#define I2S_MCLK_INVERT     0

// Marges proportionnelles à la fréquence, donc constantes en durée quelle que soit SAMPLE_RATE
#define PKT_POOL_LEN        (SAMPLE_RATE / 16 / SAMPLES_PER_PACKET)                        // ~64 ms
#define I2S_DMA_DESC_NUM    ((SAMPLE_RATE / 50 + SAMPLES_PER_PACKET - 1) / SAMPLES_PER_PACKET) // ~20 ms
#define PEAK_WINDOW_PKTS    (SAMPLE_RATE / SAMPLES_PER_PACKET / 4)  // vumètre : crête sur ~250 ms
#define FULL_SCALE_24       8388608         // 2^23 : pleine échelle d'un échantillon 24 bits
#define CLIP_LEVEL_24       0x7FFF00        // au-delà : échantillon considéré comme saturé (~ -0,001 dBFS)
#define HOSTNAME            "vban-tx"
#define NVS_NAMESPACE       "vban_cfg"
#define AP_SSID             "VBAN-TX-SETUP"
#define AP_PASS             "vban1234"      // 8 caractères minimum, à personnaliser
#define MAX_STA_RETRIES     5               // échecs avant l'AP si la box n'a jamais répondu
#define STA_LOST_LIMIT      40              // échecs avant l'AP si la box était joignable (~5 min)
#define AP_RETRY_STA_MS     60000
#define OTA_VALIDATE_MS     30000           // durée de bon fonctionnement avant de valider un nouveau firmware
#define OTA_BUF_LEN         4096
#define WEB_USER            "admin"
#define WEB_PASS_DEFAULT    "vban-admin"    // à changer depuis la page dès la première connexion
#define RESET_BTN_IO        GPIO_NUM_0      // bouton BOOT : 5 s appuyé = mot de passe web par défaut
#define RESET_BTN_HOLD_MS   5000

// LED RGB adressable de l'ESP32-S3-DevKitC-1 : GPIO48 sur la carte v1.0, GPIO38 sur la v1.1
#define LED_GPIO            GPIO_NUM_48
#define LED_PCT_DEFAULT     5               // luminosité par défaut, en % du curseur de la page web
#define LED_PCT_MAX_POWER   50              // curseur à 100 % = 50 % de la puissance de la LED (au-delà, elle
                                            // éblouit sans être plus lisible) ; l'éclair d'écrêtage est
                                            // toujours à ce maximum, quel que soit le curseur
#define LED_MUTE_MS         2000            // signal nul depuis ce délai : WM8782S considéré muet

// Couleurs de la LED d'état (0xRRGGBB, avant réduction selon la luminosité)
#define C_OFF               0x000000
#define C_WHITE             0xFFFFFF
#define C_RED               0xFF0000
#define C_GREEN             0x00FF00
#define C_BLUE              0x0000FF
#define C_ORANGE            0xFF5000
#define C_YELLOW            0xFFC000
#define C_VIOLET            0xA000FF

// ============================================================================
// 2. CONFIGURATION & NVS
// ============================================================================
typedef struct {
    char     dest_ip[16];
    uint16_t dest_port;
    char     stream_name[17];
    char     wifi_ssid[33];
    char     wifi_pass[65];
    char     web_pass[65];
    bool     led_on;            // LED d'état allumée (réglable depuis la page web)
    uint8_t  led_pct;           // luminosité de la LED, 1 à 100 %, sauf écrêtage (page web)
} config_t;

static config_t g_cfg = {
    .dest_ip     = "192.168.1.50",
    .dest_port   = 6980,
    .stream_name = "ESP32_" SR_LABEL "K",
    .web_pass    = WEB_PASS_DEFAULT,
    .led_on      = true,
    .led_pct     = LED_PCT_DEFAULT,
};

// g_cfg est modifiée par la page web (httpd) et par le bouton BOOT (network_task) : accès sous verrou
static SemaphoreHandle_t s_cfg_mtx;
#define CFG_LOCK()   xSemaphoreTake(s_cfg_mtx, portMAX_DELAY)
#define CFG_UNLOCK() xSemaphoreGive(s_cfg_mtx)

// Mode Wi-Fi changé par network_task et, le temps d'une recherche de réseaux, par la page web
static SemaphoreHandle_t s_wifi_mtx;

// Statistiques d'émission : chaque compteur n'a qu'une tâche qui l'écrit (pas d'incrément concurrent)
static volatile uint32_t s_pkts_sent = 0;       // vban_send_task
static volatile uint32_t s_pkts_dropped = 0;    // vban_send_task : réseau absent ou erreur d'envoi
static volatile uint32_t s_pkts_overrun = 0;    // i2s_capture_task : plus de tampon libre
static volatile int32_t  s_peak[2] = {0};       // i2s_capture_task : crête 24 bits G/D sur ~250 ms
static volatile uint32_t s_clips = 0;           // i2s_capture_task : échantillons saturés depuis le démarrage
static char              s_clock_desc[96] = "détection en cours";  // écrit une fois par init_i2s_wm8782

// États signalés par la LED en plus du réseau et de l'audio
static volatile bool       s_ota_active = false;    // httpd : réception d'un firmware
static volatile bool       s_btn_held = false;      // network_task : bouton BOOT enfoncé
static volatile uint32_t   s_led_evt_rgb = C_OFF;   // événement ponctuel : couleur fixe...
static volatile TickType_t s_led_evt_until = 0;     // ...jusqu'à cet instant

static void led_event(uint32_t rgb, uint32_t ms)
{
    s_led_evt_rgb = rgb;
    s_led_evt_until = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
}

// États de la LED, dans l'ordre de la légende de la page web (section 6 : couleurs et priorités)
typedef enum {
    LS_OTA, LS_OTA_OK, LS_OTA_FAIL, LS_PWD, LS_BTN, LS_MUTE, LS_CLIP, LS_LOSS,
    LS_ETH, LS_ETH_WAIT, LS_WIFI, LS_WIFI_CONN, LS_AP, LS_BOOT, LS_COUNT
} led_state_t;
static volatile bool        s_led_on = true;        // copie de g_cfg.led_on lue sans verrou par la tâche LED
static volatile uint8_t     s_led_pct = LED_PCT_DEFAULT;    // copie de g_cfg.led_pct, idem
static volatile led_state_t s_led_state = LS_BOOT;  // état courant, affiché par la page même LED éteinte

static float peak_dbfs(int32_t peak)
{
    return peak > 0 ? 20.0f * log10f((float)peak / FULL_SCALE_24) : -144.0f;
}

// Cible du flux, transmise à la tâche d'envoi par une file d'une case (sans accès concurrent)
typedef struct {
    struct sockaddr_in addr;
    char name[16];
} stream_target_t;

static QueueHandle_t g_target_q;

// À appeler verrou pris (ou avant le démarrage des tâches)
static void publish_target(void)
{
    stream_target_t t = {0};
    t.addr.sin_family = AF_INET;
    t.addr.sin_port   = htons(g_cfg.dest_port);
    inet_pton(AF_INET, g_cfg.dest_ip, &t.addr.sin_addr);
    memcpy(t.name, g_cfg.stream_name, strnlen(g_cfg.stream_name, sizeof(t.name)));
    xQueueOverwrite(g_target_q, &t);
    ESP_LOGI(TAG, "Flux VBAN '%s' -> %s:%u", g_cfg.stream_name, g_cfg.dest_ip, g_cfg.dest_port);
}

static void config_load_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGW(TAG, "NVS vide : paramètres par défaut");
        return;
    }
    size_t len;
    len = sizeof(g_cfg.dest_ip);     nvs_get_str(h, "dest_ip", g_cfg.dest_ip, &len);
    nvs_get_u16(h, "dest_port", &g_cfg.dest_port);
    len = sizeof(g_cfg.stream_name); nvs_get_str(h, "stream", g_cfg.stream_name, &len);
    len = sizeof(g_cfg.wifi_ssid);   nvs_get_str(h, "ssid", g_cfg.wifi_ssid, &len);
    len = sizeof(g_cfg.wifi_pass);   nvs_get_str(h, "pass", g_cfg.wifi_pass, &len);
    len = sizeof(g_cfg.web_pass);    nvs_get_str(h, "web_pass", g_cfg.web_pass, &len);
    uint8_t led = 1;
    nvs_get_u8(h, "led", &led);
    g_cfg.led_on = led != 0;
    uint8_t pct = LED_PCT_DEFAULT;
    nvs_get_u8(h, "led_pct", &pct);
    g_cfg.led_pct = pct >= 1 && pct <= 100 ? pct : LED_PCT_DEFAULT;
    nvs_close(h);
}

static esp_err_t config_save_nvs(const config_t *c)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h), TAG, "nvs_open");
    esp_err_t err = nvs_set_str(h, "dest_ip", c->dest_ip);
    if (err == ESP_OK) err = nvs_set_u16(h, "dest_port", c->dest_port);
    if (err == ESP_OK) err = nvs_set_str(h, "stream", c->stream_name);
    if (err == ESP_OK) err = nvs_set_str(h, "ssid", c->wifi_ssid);
    if (err == ESP_OK) err = nvs_set_str(h, "pass", c->wifi_pass);
    if (err == ESP_OK) err = nvs_set_str(h, "web_pass", c->web_pass);
    if (err == ESP_OK) err = nvs_set_u8(h, "led", c->led_on);
    if (err == ESP_OK) err = nvs_set_u8(h, "led_pct", c->led_pct);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

// ============================================================================
// 3. RÉSEAU : ETHERNET -> WI-FI STA -> POINT D'ACCÈS
// ============================================================================
typedef enum { WL_OFF, WL_STA, WL_AP } wifi_role_t;

static volatile bool        s_eth_started = false;   // pilote W5500 démarré
static volatile bool        s_eth_link = false;      // câble branché
static volatile bool        s_eth_ip = false;        // adresse obtenue
static volatile wifi_role_t s_wifi = WL_OFF;
static volatile bool        s_sta_up = false;        // Wi-Fi STA connecté avec une IP
static volatile bool        s_sta_seen = false;      // la box a répondu au moins une fois
static volatile bool        s_sta_retry_pending = false;
static volatile TickType_t  s_sta_retry_at = 0;
static volatile int         s_sta_failures = 0;
static char                 s_ip_str[16] = "-";
static esp_netif_t         *s_sta_netif = NULL;

// Vrai si un paquet UDP a une chance de partir
static bool net_ready(void)
{
    return s_eth_ip || s_wifi == WL_AP || (s_wifi == WL_STA && s_sta_up);
}

// Le gestionnaire ne fait que noter l'état ; les bascules sont faites par network_task
static void net_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) {
            s_eth_link = true;
        } else if (id == ETHERNET_EVENT_DISCONNECTED) {
            s_eth_link = false;
            s_eth_ip = false;
            ESP_LOGW(TAG, "Câble Ethernet débranché");
        }
    } else if (base == WIFI_EVENT) {
        if (s_wifi != WL_STA) return;               // événements tardifs ignorés
        if (id == WIFI_EVENT_STA_START) {
            esp_wifi_connect();
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            const wifi_event_sta_disconnected_t *ev = data;
            s_sta_up = false;
            s_sta_failures++;
            // Reconnexion différée (délai croissant) : c'est network_task qui rappelle esp_wifi_connect()
            s_sta_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(MIN(s_sta_failures * 1000, 8000));
            s_sta_retry_pending = true;
            ESP_LOGW(TAG, "Wi-Fi non connecté (raison %d, échec %d)", ev->reason, s_sta_failures);
        }
    } else if (base == IP_EVENT) {
        if (id == IP_EVENT_ETH_LOST_IP) {
            s_eth_ip = false;
        } else if (id == IP_EVENT_STA_LOST_IP) {
            s_sta_up = false;
        } else if (id == IP_EVENT_ETH_GOT_IP || id == IP_EVENT_STA_GOT_IP) {
            const ip_event_got_ip_t *ev = data;
            snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&ev->ip_info.ip));
            if (id == IP_EVENT_ETH_GOT_IP) {
                s_eth_ip = true;
            } else {
                s_sta_up = true;
                s_sta_seen = true;
                s_sta_failures = 0;
                s_sta_retry_pending = false;
            }
            ESP_LOGI(TAG, "IP %s : %s", id == IP_EVENT_ETH_GOT_IP ? "Ethernet" : "Wi-Fi", s_ip_str);
        }
    }
}

static void wifi_off(void)
{
    s_wifi = WL_OFF;        // avant l'arrêt, pour ignorer les événements tardifs
    s_sta_up = false;
    s_sta_retry_pending = false;
    esp_wifi_stop();
}

static void wifi_start_ap(void)
{
    wifi_off();
    wifi_config_t cfg = {
        .ap = {
            .ssid = AP_SSID,
            .ssid_len = sizeof(AP_SSID) - 1,
            .password = AP_PASS,
            .channel = 6,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    s_wifi = WL_AP;
    snprintf(s_ip_str, sizeof(s_ip_str), "192.168.4.1");
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGW(TAG, "Point d'accès '%s' : http://192.168.4.1", AP_SSID);
}

static void wifi_start_sta(void)
{
    if (g_cfg.wifi_ssid[0] == '\0') {
        wifi_start_ap();
        return;
    }
    wifi_off();
    wifi_config_t cfg = {0};
    CFG_LOCK();
    memcpy(cfg.sta.ssid, g_cfg.wifi_ssid, strnlen(g_cfg.wifi_ssid, sizeof(cfg.sta.ssid)));
    memcpy(cfg.sta.password, g_cfg.wifi_pass, strnlen(g_cfg.wifi_pass, sizeof(cfg.sta.password)));
    CFG_UNLOCK();
    cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;                 // meilleur signal si plusieurs bornes (répéteur, mesh)
    cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    cfg.sta.threshold.authmode = cfg.sta.password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;                              // WPA3 / PMF accepté, non imposé
    cfg.sta.pmf_cfg.required = false;
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    if (esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK) {
        wifi_start_ap();
        return;
    }
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);           // plus stable que HT40 en 2,4 GHz

    s_sta_failures = 0;
    s_sta_seen = false;
    s_sta_retry_pending = false;
    s_wifi = WL_STA;
    ESP_LOGI(TAG, "Connexion Wi-Fi à '%s'...", (const char *)cfg.sta.ssid);
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);                               // pas d'économie d'énergie : latence minimale
}

static void network_task(void *arg)
{
    // Au démarrage, laisse à l'Ethernet le temps d'obtenir une adresse (sauf s'il est absent ou sans câble)
    for (int i = 0; i < 60 && !s_eth_ip; i++) {
        if (!s_eth_started || (!s_eth_link && i >= 30)) break;
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    TickType_t ap_since = 0;
    TickType_t stats_at = xTaskGetTickCount();
    uint32_t last_sent = 0, last_drop = 0, last_ovr = 0, last_clips = 0;
    bool app_validated = false;
    int btn_count = 0;

    // Bouton BOOT (à presser une fois démarré : appuyé pendant le reset, il lance le mode téléchargement)
    const gpio_config_t btn = {
        .pin_bit_mask = 1ULL << RESET_BTN_IO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn);

    while (1) {
        TickType_t now = xTaskGetTickCount();

        // Appui long : rétablit le mot de passe de la page web (en cas d'oubli)
        if (gpio_get_level(RESET_BTN_IO) == 0) {
            s_btn_held = true;
            if (++btn_count == RESET_BTN_HOLD_MS / 500) {
                CFG_LOCK();
                strlcpy(g_cfg.web_pass, WEB_PASS_DEFAULT, sizeof(g_cfg.web_pass));
                config_save_nvs(&g_cfg);
                CFG_UNLOCK();
                led_event(C_WHITE, 2000);
                ESP_LOGW(TAG, "Mot de passe web rétabli : %s / %s", WEB_USER, WEB_PASS_DEFAULT);
            }
        } else {
            s_btn_held = false;
            btn_count = 0;
        }

        // Après une mise à jour OTA, le firmware n'est validé qu'après 30 s sans plantage avec un réseau
        // joignable (donc la page web accessible). Un redémarrage avant : retour à l'ancienne version.
        if (!app_validated && net_ready() && now > pdMS_TO_TICKS(OTA_VALIDATE_MS)) {
            esp_ota_img_states_t state;
            if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
                state == ESP_OTA_IMG_PENDING_VERIFY) {
                esp_ota_mark_app_valid_cancel_rollback();
                ESP_LOGI(TAG, "Nouveau firmware validé");
            }
            app_validated = true;
        }
        // Bascules Wi-Fi sous verrou : la recherche de réseaux (page web) change aussi le mode Wi-Fi
        xSemaphoreTake(s_wifi_mtx, portMAX_DELAY);
        if (s_eth_ip) {
            if (s_wifi != WL_OFF) {
                ESP_LOGI(TAG, "Ethernet actif : arrêt du Wi-Fi");
                wifi_off();
            }
        } else if (s_wifi == WL_OFF) {
            wifi_start_sta();
            ap_since = now;
        } else if (s_wifi == WL_STA) {
            if (s_sta_retry_pending && (int32_t)(now - s_sta_retry_at) >= 0) {
                s_sta_retry_pending = false;
                esp_wifi_connect();
            }
            if (s_sta_failures > (s_sta_seen ? STA_LOST_LIMIT : MAX_STA_RETRIES)) {
                ESP_LOGW(TAG, "Wi-Fi injoignable : bascule en point d'accès");
                wifi_start_ap();
                ap_since = now;
            }
        } else if (s_wifi == WL_AP && g_cfg.wifi_ssid[0] != '\0' &&
                   now - ap_since > pdMS_TO_TICKS(AP_RETRY_STA_MS)) {
            // Retente la box de temps en temps, sauf si quelqu'un est en train de configurer
            wifi_sta_list_t clients = {0};
            if (esp_wifi_ap_get_sta_list(&clients) == ESP_OK && clients.num == 0) wifi_start_sta();
            ap_since = xTaskGetTickCount();
        }
        xSemaphoreGive(s_wifi_mtx);

        if (now - stats_at >= pdMS_TO_TICKS(10000)) {
            stats_at = now;
            uint32_t sent = s_pkts_sent, drop = s_pkts_dropped, ovr = s_pkts_overrun, clips = s_clips;
            int32_t pk_l = s_peak[0], pk_r = s_peak[1];
            ESP_LOGI(TAG, "Flux : %lu paquets envoyés, %lu perdus, %lu débordements, %lu écrêtages (sur 10 s) ; "
                     "crête G %.1f / D %.1f dBFS",
                     (unsigned long)(sent - last_sent), (unsigned long)(drop - last_drop),
                     (unsigned long)(ovr - last_ovr), (unsigned long)(clips - last_clips),
                     peak_dbfs(pk_l), peak_dbfs(pk_r));
            // Un vrai convertisseur produit toujours un peu de bruit : un zéro parfait signale DOUT inactif
            if (pk_l == 0 && pk_r == 0) {
                ESP_LOGW(TAG, "WM8782S muet : vérifier VCC, 24.576MHz -> MCLK et GPIO4, BICK, LRCK et DATA");
            }
            last_sent = sent;
            last_drop = drop;
            last_ovr = ovr;
            last_clips = clips;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static esp_err_t init_ethernet(void)
{
    esp_netif_inherent_config_t inherent = ESP_NETIF_INHERENT_DEFAULT_ETH();
    inherent.route_prio = 200;      // prioritaire sur le Wi-Fi STA (100)
    const esp_netif_config_t netif_cfg = { .base = &inherent, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH };
    esp_netif_t *netif = esp_netif_new(&netif_cfg);
    esp_netif_set_hostname(netif, HOSTNAME);

    const spi_bus_config_t bus = {
        .miso_io_num = ETH_MISO_IO,
        .mosi_io_num = ETH_MOSI_IO,
        .sclk_io_num = ETH_SCLK_IO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(ETH_SPI_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "bus SPI");

    spi_device_interface_config_t dev = {
        .mode = 0,
        .clock_speed_hz = 40 * 1000 * 1000,   // 80 MHz / 2 ; à baisser (26,7 ou 20 MHz) si le câblage est long
        .spics_io_num = ETH_CS_IO,
        .queue_size = 20,
    };
    eth_w5500_config_t w5500 = ETH_W5500_DEFAULT_CONFIG(ETH_SPI_HOST, &dev);
    w5500.int_gpio_num = ETH_INT_IO;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.reset_gpio_num = ETH_RST_IO;

    esp_eth_config_t drv = ETH_DEFAULT_CONFIG(esp_eth_mac_new_w5500(&w5500, &mac_cfg),
                                              esp_eth_phy_new_w5500(&phy_cfg));
    esp_eth_handle_t eth = NULL;
    ESP_RETURN_ON_ERROR(esp_eth_driver_install(&drv, &eth), TAG, "W5500 introuvable");

    uint8_t addr[6];
    ESP_RETURN_ON_ERROR(esp_read_mac(addr, ESP_MAC_ETH), TAG, "adresse MAC");
    ESP_RETURN_ON_ERROR(esp_eth_ioctl(eth, ETH_CMD_S_MAC_ADDR, addr), TAG, "adresse MAC");
    ESP_RETURN_ON_ERROR(esp_netif_attach(netif, esp_eth_new_netif_glue(eth)), TAG, "netif");
    return esp_eth_start(eth);
}

static void init_network(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    s_sta_netif = esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();
    esp_netif_set_hostname(s_sta_netif, HOSTNAME);

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, net_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, net_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, net_event_handler, NULL));

    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));   // évite des écritures flash
    if (esp_wifi_set_country_code("FR", true) != ESP_OK) {     // canaux 1 à 13
        ESP_LOGW(TAG, "Code pays Wi-Fi non appliqué");
    }

    // mDNS démarré avant les interfaces pour ne rater aucun événement
    ESP_ERROR_CHECK(mdns_init());
    ESP_ERROR_CHECK(mdns_hostname_set(HOSTNAME));
    ESP_ERROR_CHECK(mdns_instance_name_set("Emetteur Audio VBAN " SR_LABEL "kHz"));
    ESP_ERROR_CHECK(mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0));

    if (init_ethernet() == ESP_OK) {
        s_eth_started = true;
    } else {
        ESP_LOGE(TAG, "Ethernet indisponible, Wi-Fi uniquement");
    }
}

// ============================================================================
// 4. SERVEUR WEB DE CONFIGURATION (CORE 0)
// ============================================================================
// Page autonome (aucune ressource externe : elle doit marcher en point d'accès, sans Internet).
// Chaîne de format printf : tout « % » littéral est doublé. Arguments, dans l'ordre :
//   bandeau mot de passe, envoyés, perdus, débordements, réseau, version, partition, IP, port, flux, SSID,
//   case LED ("checked" ou vide), luminosité LED (%)
static const char HTML_PAGE[] =
    "<!DOCTYPE html><html lang='fr'><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<link rel='icon' href='data:,'><title>VBAN TX · " SR_LABEL " kHz</title><style>"
    ":root{--bg:#0d1117;--card:#161b22;--in:#0d1117;--bd:#262f3a;--tx:#e6edf3;--mu:#8b949e;"
    "--ac:#2dd4bf;--ok:#3fb950;--wa:#d29922;--er:#f85149;--bl:#58a6ff}"
    "*{box-sizing:border-box}"
    "body{margin:0;font:15px/1.5 system-ui,-apple-system,'Segoe UI',Roboto,sans-serif;color:var(--tx);"
    "background:radial-gradient(1200px 500px at 10%% -10%%,#12363a 0,transparent 60%%),var(--bg);min-height:100vh}"
    ".wrap{max-width:900px;margin:0 auto;padding:22px 16px 40px}"
    "header{display:flex;flex-wrap:wrap;align-items:center;gap:14px;margin-bottom:18px}"
    ".logo{width:46px;height:46px;border-radius:13px;flex:none;display:grid;place-items:center;"
    "background:linear-gradient(135deg,#2dd4bf,#3b82f6);box-shadow:0 6px 20px #2dd4bf33}"
    "h1{font-size:1.35rem;margin:0;letter-spacing:.3px}"
    ".sub{color:var(--mu);font-size:.85rem}"
    ".pill{margin-left:auto;display:flex;align-items:center;gap:8px;padding:7px 14px;border-radius:999px;"
    "background:var(--card);border:1px solid var(--bd);font-size:.85rem;white-space:nowrap}"
    ".dot{width:9px;height:9px;border-radius:50%%;background:var(--mu)}"
    ".ok .dot{background:var(--ok);box-shadow:0 0 0 4px #3fb95030}"
    ".wait .dot{background:var(--bl);animation:bl 1s infinite}"
    ".warn .dot{background:var(--wa);animation:bl 1s infinite}"
    ".err .dot{background:var(--er);animation:bl .5s infinite}"
    "@keyframes bl{50%%{opacity:.2}}"
    ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%%,380px),1fr));gap:14px}"
    ".card{background:var(--card);border:1px solid var(--bd);border-radius:16px;padding:18px 20px}"
    ".full{grid-column:1/-1}"
    "h2{display:flex;align-items:center;gap:8px;margin:0 0 14px;font-size:.75rem;font-weight:600;"
    "text-transform:uppercase;letter-spacing:.1em;color:var(--mu)}"
    ".badge{margin-left:auto;padding:2px 10px;border-radius:999px;font-size:.72rem;letter-spacing:0;"
    "text-transform:none;background:#3fb95022;color:var(--ok)}"
    ".badge.bad{background:#f8514922;color:var(--er)}"
    ".warnb{background:#d2992218;border:1px solid #d2992260;color:#f2cc60;padding:10px 14px;"
    "border-radius:12px;margin-bottom:14px;font-size:.9rem}"
    // Vumètre : dégradé fixe, masqué depuis la droite ; trait blanc = crête maintenue 2 s
    ".ch{display:grid;grid-template-columns:16px 1fr 76px;align-items:center;gap:12px;margin:12px 0}"
    ".ch b{color:var(--mu)}"
    ".tr{position:relative;height:16px;border-radius:8px;overflow:hidden;"
    "background:linear-gradient(90deg,#1f7a35 0,#3fb950 70%%,#d29922 85%%,#f85149 100%%)}"
    ".cv{position:absolute;top:0;right:0;bottom:0;width:100%%;background:#0b0f14;transition:width .25s}"
    ".pk{position:absolute;top:0;bottom:0;left:-3px;width:2px;background:#fff;transition:left .25s}"
    ".val{text-align:right;font-variant-numeric:tabular-nums;font-size:.95rem}"
    ".scale{display:flex;justify-content:space-between;margin:0 88px 0 28px;color:var(--mu);font-size:.7rem}"
    ".tiles{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}"
    "@media(max-width:560px){.tiles{grid-template-columns:repeat(2,1fr)}.pill{padding:5px 10px;font-size:.78rem}}"
    ".tile{background:var(--in);border:1px solid var(--bd);border-radius:12px;padding:10px 12px}"
    ".tile small,.tile i{display:block;color:var(--mu);font-size:.72rem;font-style:normal}"
    ".tile span{font-size:1.3rem;font-weight:600;font-variant-numeric:tabular-nums}"
    "dl{display:grid;grid-template-columns:auto 1fr;gap:8px 16px;margin:14px 0 0;font-size:.9rem}"
    "dt{color:var(--mu)}dd{margin:0;text-align:right;word-break:break-word}"
    ".cols{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:0 26px}"
    "fieldset{border:0;padding:0;margin:0 0 18px}"
    "legend{font-weight:600;font-size:.95rem;padding:0}"
    "label{display:block;margin-top:10px;font-size:.8rem;color:var(--mu)}"
    "input{width:100%%;margin-top:5px;padding:10px 12px;border-radius:9px;border:1px solid var(--bd);"
    "background:var(--in);color:var(--tx);font:inherit;transition:border-color .15s,box-shadow .15s}"
    "input:focus{outline:0;border-color:var(--ac);box-shadow:0 0 0 3px #2dd4bf2e}"
    ".row{display:grid;grid-template-columns:2fr 1fr;gap:10px}"
    "button{width:100%%;padding:12px;border:0;border-radius:10px;cursor:pointer;font:600 .95rem system-ui,sans-serif;"
    "color:#03201c;background:linear-gradient(135deg,#2dd4bf,#22b8a8);transition:filter .15s}"
    "button:hover{filter:brightness(1.1)}button:disabled{opacity:.5;cursor:wait}"
    // Recherche Wi-Fi : bouton secondaire, liste des réseaux avec barres de signal
    ".inl{display:grid;grid-template-columns:1fr auto;gap:8px;align-items:end}"
    ".sec{width:auto;padding:10px 14px;background:none;color:var(--ac);border:1px solid var(--bd)}"
    ".sec:hover{border-color:var(--ac);filter:none}"
    "#nets{margin-top:8px;max-height:290px;overflow:auto;border:1px solid var(--bd);border-radius:10px;"
    "background:var(--in);color:var(--mu);font-size:.85rem}"
    "#nets p{margin:0;padding:10px 12px}"
    ".net{display:grid;grid-template-columns:1fr auto;column-gap:12px;width:100%%;padding:8px 12px;"
    "border:0;border-bottom:1px solid var(--bd);border-radius:0;background:none;color:var(--tx);"
    "text-align:left;font:inherit;cursor:pointer}"
    ".net:last-child{border-bottom:0}.net:hover{background:#2dd4bf14;filter:none}"
    ".nm{font-weight:600;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}"
    ".mt{grid-row:2;color:var(--mu);font-size:.75rem}"
    ".sig{grid-row:1/3;grid-column:2;align-self:center;display:flex;gap:2px;align-items:flex-end;height:16px}"
    ".sig i{width:4px;border-radius:1px;background:#30363d}"
    ".sig i:nth-child(1){height:25%%}.sig i:nth-child(2){height:50%%}.sig i:nth-child(3){height:75%%}"
    ".sig i:nth-child(4){height:100%%}.sig i.on{background:var(--ac)}"
    // LED d'état : interrupteur, légende des couleurs (pastilles animées comme la LED), état courant surligné
    ".tg{margin:0 0 0 auto;display:flex;align-items:center;gap:8px;font-size:.8rem;color:var(--tx);"
    "text-transform:none;letter-spacing:0;font-weight:500;cursor:pointer}"
    ".tg input{-webkit-appearance:none;appearance:none;position:relative;flex:none;width:38px;height:22px;"
    "margin:0;padding:0;border:0;border-radius:11px;background:#30363d;cursor:pointer;transition:background .2s}"
    ".tg input:before{content:'';position:absolute;top:3px;left:3px;width:16px;height:16px;border-radius:50%%;"
    "background:#fff;transition:left .2s}"
    ".tg input:checked{background:var(--ac)}.tg input:checked:before{left:19px}"
    ".note{margin:-4px 0 12px;color:var(--mu);font-size:.82rem}"
    ".rg{display:grid;grid-template-columns:auto 1fr auto;align-items:center;gap:12px;margin:0 0 6px;"
    "font-size:.85rem;color:var(--tx)}.rg b{min-width:48px;text-align:right;font-variant-numeric:tabular-nums}"
    ".rg input{margin:0;padding:0;border:0;background:none;box-shadow:none;accent-color:var(--ac);cursor:pointer}"
    ".rg input:focus{box-shadow:none}"
    ".leg{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%%,300px),1fr));gap:4px 12px}"
    ".lr{display:grid;grid-template-columns:16px 1fr;column-gap:12px;align-items:center;padding:6px 10px;"
    "border:1px solid transparent;border-radius:10px}"
    ".lr b{font-size:.85rem;font-weight:600}.lr span{grid-column:2;color:var(--mu);font-size:.78rem}"
    ".lr.cur{border-color:var(--ac);background:#2dd4bf12}"
    ".lr.cur b:after{content:' · actuellement';color:var(--ac);font-weight:500}"
    ".sw{grid-row:1/3;width:14px;height:14px;border-radius:50%%;background:var(--c);box-shadow:0 0 8px var(--c)}"
    ".vi{--c:#b44dff}.rd{--c:#ff453a}.wh{--c:#f0f0f0}.ye{--c:#ffc400}.gr{--c:#32d74b}.bu{--c:#3a7bff}.or{--c:#ff7a1a}"
    // Seule la pastille de l'état courant s'anime (clignotement ou éclair, comme la LED)
    ".cur .bf{animation:bk .25s infinite}.cur .bs{animation:bk 1s infinite}.cur .fl{animation:fl 1.2s infinite}"
    "@keyframes bk{0%%,49%%{opacity:1}50%%,100%%{opacity:.12}}"
    "@keyframes fl{0%%,14%%{opacity:1}15%%,100%%{opacity:.12}}"
    ".drop{display:block;margin:0 0 12px;padding:22px;text-align:center;border:1.5px dashed var(--bd);"
    "border-radius:12px;color:var(--mu);cursor:pointer;transition:.15s}"
    ".drop:hover,.drop.on{border-color:var(--ac);color:var(--tx);background:#2dd4bf0d}"
    ".drop input{display:none}"
    ".bar{height:8px;margin-top:14px;border-radius:4px;background:var(--in);overflow:hidden}"
    ".bar div{height:100%%;width:0;background:linear-gradient(90deg,#2dd4bf,#3b82f6);transition:width .2s}"
    "#st{margin:8px 0 0;color:var(--mu);font-size:.85rem;min-height:1.2em}"
    "#toast{position:fixed;left:50%%;bottom:22px;max-width:90%%;padding:11px 18px;border-radius:12px;"
    "background:#238636;color:#fff;font-size:.9rem;opacity:0;pointer-events:none;"
    "transform:translate(-50%%,20px);transition:.3s;box-shadow:0 8px 30px #0008}"
    "#toast.show{opacity:1;transform:translate(-50%%,0)}#toast.bad{background:#b62324}"
    "footer{margin-top:24px;text-align:center;color:var(--mu);font-size:.75rem}"
    "</style></head><body><div class='wrap'>%s"
    "<header><div class='logo'><svg width='24' height='24' viewBox='0 0 24 24' fill='none' stroke='#fff' "
    "stroke-width='2.2' stroke-linecap='round'><path d='M3 10v4M7 6v12M11 3v18M15 7v10M19 10v4'/></svg></div>"
    "<div><h1>VBAN TX</h1><div class='sub'>WM8782S · " SR_LABEL " kHz · " BITS_LABEL " bits · stéréo</div></div>"
    "<div class='pill wait' id='pill'><span class='dot'></span><span id='pt'>Connexion…</span></div></header>"
    "<div class='grid'>"
    "<section class='card full'><h2>Niveau d’entrée<span class='badge' id='ab'>…</span></h2>"
    "<div class='ch'><b>G</b><div class='tr'><div class='cv' id='cl'></div><div class='pk' id='hl'></div></div>"
    "<span class='val' id='vl'>−∞</span></div>"
    "<div class='ch'><b>D</b><div class='tr'><div class='cv' id='cr'></div><div class='pk' id='hr'></div></div>"
    "<span class='val' id='vr'>−∞</span></div>"
    "<div class='scale'><span>−60</span><span>−48</span><span>−36</span><span>−24</span><span>−12</span>"
    "<span>0 dBFS</span></div></section>"
    "<section class='card'><h2>Flux audio</h2><div class='tiles'>"
    "<div class='tile'><small>Envoyés</small><span id='sent'>%lu</span><i id='rs'>— /s</i></div>"
    "<div class='tile'><small>Perdus</small><span id='lost'>%lu</span><i>réseau</i></div>"
    "<div class='tile'><small>Débordements</small><span id='ovr'>%lu</span><i>tampon</i></div>"
    "<div class='tile'><small>Écrêtages</small><span id='clip'>0</span><i>échantillons</i></div></div>"
    "<dl><dt>Destination</dt><dd id='dst'>—</dd><dt>Horloge</dt><dd id='clk'>—</dd></dl></section>"
    "<section class='card'><h2>Appareil</h2><dl style='margin:0'>"
    "<dt>Réseau</dt><dd id='net'>%s</dd><dt>Nom mDNS</dt><dd>" HOSTNAME ".local</dd>"
    "<dt>En service depuis</dt><dd id='up'>—</dd><dt>Firmware</dt><dd>%s (%s)</dd></dl></section>"
    "<section class='card full'><h2>Configuration</h2><form id='cfg' method='post' action='/save'>"
    "<div class='cols'><fieldset><legend>Destination du flux</legend><div class='row'>"
    "<label>Adresse IP du récepteur<input name='ip' value='%s' maxlength='15' inputmode='decimal' required></label>"
    "<label>Port UDP<input name='port' type='number' min='1' max='65535' value='%u' required></label></div>"
    "<label>Nom du flux (16 caractères max)<input name='stream' value='%s' maxlength='16' required></label></fieldset>"
    "<fieldset><legend>Wi-Fi</legend><div class='inl'>"
    "<label>Réseau (SSID)<input name='ssid' value='%s' maxlength='32'></label>"
    "<button type='button' class='sec' id='sc' onclick='scan()'>Rechercher</button></div>"
    "<div id='nets' hidden></div>"
    "<label>Mot de passe<input name='pass' type='password' maxlength='63' placeholder='Vide = inchangé' "
    "autocomplete='new-password'></label></fieldset>"
    "<fieldset><legend>Accès à cette page</legend>"
    "<label>Nouveau mot de passe (identifiant " WEB_USER ")<input name='wp1' type='password' minlength='8' "
    "maxlength='64' placeholder='8 caractères min. ; vide = inchangé' autocomplete='new-password'></label>"
    "<label>Confirmation<input name='wp2' type='password' maxlength='64' autocomplete='new-password'></label>"
    "</fieldset></div><button id='sv'>Enregistrer</button></form></section>"
    "<section class='card full'><h2>LED d’état<label class='tg'><span id='lts'>Allumée</span>"
    "<input type='checkbox' id='lt' %s onchange='led(this.checked)'></label></h2>"
    "<label class='rg'>Luminosité<input type='range' id='lb' min='1' max='100' value='%u' "
    "oninput='lbv()' onchange='lum(this.value)'><b id='lbv'></b></label>"
    "<p class='note'>Sauf l’éclair rouge d’écrêtage, toujours au maximum pour rester visible. "
    "Éteinte, la LED ne s’allume plus que pendant l’appui sur BOOT ; l’état reste surligné ci-dessous.</p>"
    "<div class='leg'>"
    "<div class='lr' id='l0'><i class='sw vi bf'></i><b>Violet clignotant rapide</b><span>Mise à jour du firmware en cours</span></div>"
    "<div class='lr' id='l1'><i class='sw vi'></i><b>Violet fixe</b><span>Mise à jour réussie, redémarrage</span></div>"
    "<div class='lr' id='l2'><i class='sw rd'></i><b>Rouge fixe 3 s</b><span>Mise à jour refusée ou échouée</span></div>"
    "<div class='lr' id='l3'><i class='sw wh'></i><b>Blanc fixe 2 s</b><span>Mot de passe de la page rétabli (BOOT 5 s)</span></div>"
    "<div class='lr' id='l4'><i class='sw wh bf'></i><b>Blanc clignotant rapide</b><span>Bouton BOOT enfoncé</span></div>"
    "<div class='lr' id='l5'><i class='sw rd bf'></i><b>Rouge clignotant rapide</b><span>WM8782S muet : aucun signal depuis 2 s</span></div>"
    "<div class='lr' id='l6'><i class='sw rd fl'></i><b>Éclair rouge</b><span>Écrêtage : niveau d’entrée trop fort</span></div>"
    "<div class='lr' id='l7'><i class='sw ye fl'></i><b>Éclair jaune</b><span>Paquets perdus</span></div>"
    "<div class='lr' id='l8'><i class='sw gr'></i><b>Vert fixe</b><span>Ethernet connecté, flux émis</span></div>"
    "<div class='lr' id='l9'><i class='sw gr bs'></i><b>Vert clignotant lent</b><span>Câble Ethernet branché, attente d’une adresse</span></div>"
    "<div class='lr' id='l10'><i class='sw bu'></i><b>Bleu fixe</b><span>Wi-Fi connecté, flux émis</span></div>"
    "<div class='lr' id='l11'><i class='sw bu bs'></i><b>Bleu clignotant lent</b><span>Connexion Wi-Fi en cours</span></div>"
    "<div class='lr' id='l12'><i class='sw or bs'></i><b>Orange clignotant lent</b><span>Point d’accès VBAN-TX-SETUP (192.168.4.1)</span></div>"
    "<div class='lr' id='l13'><i class='sw wh'></i><b>Blanc fixe</b><span>Démarrage, recherche du réseau</span></div>"
    "</div></section>"
    "<section class='card full'><h2>Mise à jour du firmware</h2>"
    "<label class='drop' id='dz'><input type='file' id='fw' accept='.bin'>"
    "<span id='fn'>Glissez ici <b>build/vban_tx.bin</b> ou cliquez pour le choisir</span></label>"
    "<button type='button' id='upb' onclick='up()'>Mettre à jour</button>"
    "<div class='bar' id='pb' hidden><div id='pbf'></div></div><p id='st'></p></section>"
    "</div><footer>VBAN TX · ESP32-S3 · WM8782S</footer></div><div id='toast'></div>"
    "<script>"
    "var $=function(i){return document.getElementById(i)},F=$('cfg'),L=null,H=[-144,-144],HT=[0,0];"
    "function db(v){return v>0?20*Math.log10(v/8388608):-144}"     // FULL_SCALE_24
    "function pc(d){return Math.max(0,Math.min(100,(d+60)*100/60))}"
    "function fd(v){return v>-100?v.toFixed(1):'−∞'}"
    // Compteurs compacts (43 M paquets par jour à 96 kHz) ; valeur exacte au survol
    "function nf(i,v){var e=$(i);e.title=v;e.textContent=v<1e4?v:v<1e6?(v/1e3).toFixed(1)+' k':(v/1e6).toFixed(1)+' M'}"
    "function toast(t,ok){var e=$('toast');e.textContent=t;e.className='show'+(ok?'':' bad');"
    "clearTimeout(e.t);e.t=setTimeout(function(){e.className=ok?'':'bad'},4500)}"
    "function upt(s){var d=Math.floor(s/86400),h=Math.floor(s%%86400/3600),m=Math.floor(s%%3600/60);"
    "return (d?d+' j ':'')+(d||h?h+' h ':'')+m+' min'}"
    "function dst(){$('dst').textContent=F.ip.value+':'+F.port.value+' · '+F.stream.value}"
    "var MODE={eth:['Ethernet','ok'],wifi:['Wi-Fi','ok'],conn:['Connexion Wi-Fi…','wait'],"
    "ap:['Point d’accès','warn'],init:['Démarrage…','wait']};"
    // Une voie du vumètre : masque, crête maintenue 2 s, valeur
    "function ch(k,i,d){var n=Date.now();if(d>=H[i]||n-HT[i]>2000){H[i]=d;HT[i]=n}"
    "$('c'+k).style.width=(100-pc(d))+'%%';$('h'+k).style.left=H[i]>-60?'calc('+pc(H[i])+'%% - 2px)':'-3px';"
    "$('v'+k).textContent=fd(d)}"
    // Rafraîchit l'état chaque seconde (les identifiants Basic sont joints par le navigateur)
    "function poll(){fetch('/status',{cache:'no-store'}).then(function(r){return r.json()}).then(function(j){"
    "var m=MODE[j.mode]||MODE.init,n=Date.now(),clip=L&&j.clip>L.clip,bad=/AUCUNE|ERREUR/.test(j.clk),"
    "mute=!j.pk[0]&&!j.pk[1],b=$('ab');"
    "$('pill').className='pill '+m[1];$('pt').textContent=m[0];$('net').textContent=j.net;"
    "nf('sent',j.sent);nf('lost',j.lost);nf('ovr',j.ovr);nf('clip',j.clip);"
    "$('clk').textContent=j.clk;$('up').textContent=upt(j.up);"
    "if(L)$('rs').textContent=Math.round((j.sent-L.sent)*1000/(n-L.t))+' /s';"
    "ch('l',0,db(j.pk[0]));ch('r',1,db(j.pk[1]));"
    "b.textContent=bad?'Horloge absente':mute?'ADC muet':clip?'Écrêtage':'Signal présent';"
    "b.className='badge'+(bad||mute||clip?' bad':'');"
    "for(var i=0;i<14;i++)$('l'+i).classList.toggle('cur',i==j.led);L=j;L.t=n})"
    ".catch(function(){$('pill').className='pill err';$('pt').textContent='Hors ligne'})"
    ".finally(function(){setTimeout(poll,1000)})}"
    // Enregistrement sans quitter la page
    "F.onsubmit=function(e){e.preventDefault();var b=$('sv');b.disabled=true;"
    "fetch('/save',{method:'POST',body:new URLSearchParams(new FormData(F))}).then(function(r){"
    "return r.text().then(function(t){toast(t,r.ok);if(!r.ok)return;dst();F.pass.value=F.wp1.value=F.wp2.value='';"
    "if(/redémarrage/i.test(t))setTimeout(function(){location.reload()},12000)})})"
    ".catch(function(){toast('Erreur réseau',false)}).finally(function(){b.disabled=false})};"
    // LED d'état : appliqué et enregistré aussitôt ; interrupteur remis en place si refus
    "function lts(){$('lts').textContent=$('lt').checked?'Allumée':'Éteinte'}lts();"
    "function led(c){lts();fetch('/led',{method:'POST',body:new URLSearchParams({on:c?1:0})}).then(function(r){"
    "return r.text().then(function(t){toast(t,r.ok);if(!r.ok)throw 0})}).catch(function(x){"
    "if(x!==0)toast('Erreur réseau',false);$('lt').checked=!c;lts()})}"
    "function lbv(){$('lbv').textContent=$('lb').value+' %%'}lbv();var LB=$('lb').value;"
    "function lum(v){fetch('/led',{method:'POST',body:new URLSearchParams({lvl:v})}).then(function(r){"
    "return r.text().then(function(t){toast(t,r.ok);if(!r.ok)throw 0;LB=v})}).catch(function(x){"
    "if(x!==0)toast('Erreur réseau',false);$('lb').value=LB;lbv()})}"
    // Recherche des réseaux Wi-Fi : un clic remplit le SSID et place le curseur sur le mot de passe.
    // SSID insérés par textContent (jamais en HTML : un nom de réseau est une donnée étrangère).
    "function scan(){var b=$('sc'),l=$('nets');b.disabled=true;b.textContent='Recherche…';"
    "fetch('/scan',{cache:'no-store'}).then(function(r){if(!r.ok)return r.text().then(function(t){throw t});"
    "return r.json()}).then(function(a){l.innerHTML='';"
    "if(!a.length){var p=document.createElement('p');p.textContent='Aucun réseau trouvé';l.appendChild(p)}"
    "a.forEach(function(n){var e=document.createElement('button'),q=n.r>=-55?4:n.r>=-67?3:n.r>=-75?2:1,"
    "s='<span class=nm></span><span class=mt></span><span class=sig>';"
    "for(var i=1;i<5;i++)s+='<i'+(i<=q?' class=on':'')+'></i>';"
    "e.type='button';e.className='net';e.innerHTML=s+'</span>';e.children[0].textContent=n.s;"
    "e.children[1].textContent=(n.l?'Sécurisé':'Ouvert')+' · canal '+n.c+' · '+n.r+' dBm';"
    "e.onclick=function(){F.ssid.value=n.s;F.pass.value='';"
    "F.pass.placeholder=n.l?'Mot de passe de '+n.s:'Réseau ouvert : laisser vide';l.hidden=true;F.pass.focus()};"
    "l.appendChild(e)});l.hidden=false})"
    ".catch(function(t){toast(typeof t=='string'?t:'Recherche impossible',false)})"
    ".finally(function(){b.disabled=false;b.textContent='Rechercher'})}"
    // Mise à jour : choix ou glisser-déposer, barre de progression
    "function fname(){var f=$('fw').files[0];$('fn').textContent=f?f.name+' · '+Math.round(f.size/1024)+' Ko'"
    ":'Glissez ici build/vban_tx.bin ou cliquez pour le choisir'}"
    "$('fw').onchange=fname;var dz=$('dz');"
    "dz.ondragover=function(e){e.preventDefault();dz.classList.add('on')};"
    "dz.ondragleave=function(){dz.classList.remove('on')};"
    "dz.ondrop=function(e){e.preventDefault();dz.classList.remove('on');$('fw').files=e.dataTransfer.files;fname()};"
    "function up(){var f=$('fw').files[0],s=$('st'),b=$('upb');"
    "if(!f){toast('Choisissez d’abord le fichier .bin',false);return}"
    "b.disabled=true;$('pb').hidden=false;var x=new XMLHttpRequest();x.open('POST','/update');"
    "x.setRequestHeader('Content-Type','application/octet-stream');"
    "x.upload.onprogress=function(e){if(e.lengthComputable){var p=Math.round(e.loaded*100/e.total);"
    "$('pbf').style.width=p+'%%';s.textContent='Envoi : '+p+' %%'}};"
    "x.upload.onload=function(){s.textContent='Vérification et écriture…'};"
    "x.onload=function(){s.textContent=x.responseText;toast(x.responseText,x.status==200);"
    "if(x.status==200)setTimeout(function(){location.reload()},15000);else b.disabled=false};"
    "x.onerror=function(){toast('Erreur réseau',false);b.disabled=false};x.send(f)}"
    "dst();poll()"
    "</script></body></html>";

static void html_escape(char *dst, size_t size, const char *src)
{
    size_t n = 0;
    for (; *src; src++) {
        char one[2] = { *src, '\0' };
        const char *rep = *src == '&' ? "&amp;" : *src == '<' ? "&lt;" :
                          *src == '>' ? "&gt;" : *src == '"' ? "&quot;" :
                          *src == '\'' ? "&#39;" : one;
        size_t len = strlen(rep);
        if (n + len >= size) break;
        memcpy(dst + n, rep, len);
        n += len;
    }
    dst[n] = '\0';
}

static void url_decode(char *dst, const char *src, size_t max_len)
{
    size_t i = 0;
    while (*src && i < max_len - 1) {
        if (*src == '+') {
            dst[i++] = ' ';
            src++;
        } else if (*src == '%' && isxdigit((unsigned char)src[1]) && isxdigit((unsigned char)src[2])) {
            const char hex[3] = { src[1], src[2], '\0' };
            dst[i++] = (char)strtol(hex, NULL, 16);
            src += 3;
        } else {
            dst[i++] = *src++;
        }
    }
    dst[i] = '\0';
}

// Laisse `out` inchangé si le champ est absent
static void form_field(const char *body, const char *key, char *out, size_t out_size)
{
    char raw[200];      // un mot de passe encodé peut faire 3 fois sa longueur
    if (httpd_query_key_value(body, key, raw, sizeof(raw)) == ESP_OK) url_decode(out, raw, out_size);
}

// Lit exactement `len` octets du corps de la requête (il arrive souvent en plusieurs morceaux)
static int recv_full(httpd_req_t *req, char *buf, size_t len)
{
    size_t got = 0;
    int timeouts = 0;
    while (got < len) {
        int r = httpd_req_recv(req, buf + got, len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 3) continue;
        if (r <= 0) return -1;
        timeouts = 0;
        got += (size_t)r;
    }
    return (int)got;
}

// Comparaison en temps constant : la durée ne révèle pas combien de caractères sont justes
static bool secure_streq(const char *a, const char *b)
{
    size_t la = strlen(a), lb = strlen(b);
    unsigned char diff = (la != lb);
    for (size_t i = 0; i < la; i++) diff |= (unsigned char)a[i] ^ (unsigned char)b[i < lb ? i : 0];
    return diff == 0;
}

// Authentification HTTP Basic. Renvoie false après avoir répondu 401 : le gestionnaire doit alors s'arrêter.
static bool auth_ok(httpd_req_t *req)
{
    char hdr[160];          // "Basic " + base64("admin:" + 64 caractères) = 102 caractères
    if (httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) == ESP_OK &&
        strncmp(hdr, "Basic ", 6) == 0) {
        unsigned char dec[100];
        size_t n = 0;
        if (mbedtls_base64_decode(dec, sizeof(dec) - 1, &n,
                                  (const unsigned char *)hdr + 6, strlen(hdr + 6)) == 0) {
            dec[n] = '\0';
            char expected[sizeof(WEB_USER) + sizeof(g_cfg.web_pass)];
            CFG_LOCK();
            snprintf(expected, sizeof(expected), WEB_USER ":%s", g_cfg.web_pass);
            CFG_UNLOCK();
            if (secure_streq((const char *)dec, expected)) return true;
        }
        ESP_LOGW(TAG, "Page web : identifiants refusés");
        vTaskDelay(pdMS_TO_TICKS(1000));        // ralentit les essais en série
    }
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"VBAN TX\", charset=\"UTF-8\"");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "Authentification requise");
    return false;
}

// Protection CSRF : le navigateur joint les identifiants Basic mémorisés à toute requête vers l'appareil,
// même déclenchée par un autre site (formulaire caché). Un POST qui annonce une autre origine est refusé.
// Renvoie false après avoir répondu 403.
static bool same_origin(httpd_req_t *req)
{
    char origin[96], host[80];
    size_t olen = httpd_req_get_hdr_value_len(req, "Origin");
    if (olen == 0) return true;     // pas d'en-tête Origin : requête qui ne vient pas d'une page tierce
    if (olen < sizeof(origin) &&
        httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) == ESP_OK &&
        httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) == ESP_OK &&
        strncmp(origin, "http://", 7) == 0 && strcmp(origin + 7, host) == 0) {
        return true;
    }
    ESP_LOGW(TAG, "Page web : requête d'une autre origine refusée");
    httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Origine refusée");
    return false;
}

static void describe_network(char *out, size_t size)
{
    if (s_eth_ip) {
        snprintf(out, size, "Ethernet W5500 (%s)", s_ip_str);
    } else if (s_wifi == WL_STA && s_sta_up) {
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            snprintf(out, size, "Wi-Fi (%s, %d dBm)", s_ip_str, ap.rssi);
        } else {
            snprintf(out, size, "Wi-Fi (%s)", s_ip_str);
        }
    } else if (s_wifi == WL_STA) {
        snprintf(out, size, "Wi-Fi : connexion en cours...");
    } else if (s_wifi == WL_AP) {
        snprintf(out, size, "Point d'accès de secours (%s)", s_ip_str);
    } else {
        snprintf(out, size, "en cours...");
    }
}

static esp_err_t get_root_handler(httpd_req_t *req)
{
    if (!auth_ok(req)) return ESP_OK;
    char status[96];
    describe_network(status, sizeof(status));
    CFG_LOCK();
    const config_t c = g_cfg;
    CFG_UNLOCK();
    char stream[16 * 6 + 1], ssid[32 * 6 + 1];      // escape le plus long : "&quot;" (6)
    html_escape(stream, sizeof(stream), c.stream_name);
    html_escape(ssid, sizeof(ssid), c.wifi_ssid);

    const esp_app_desc_t *app = esp_app_get_description();
    char *page = NULL;
    if (asprintf(&page, HTML_PAGE,
                 strcmp(c.web_pass, WEB_PASS_DEFAULT) == 0
                     ? "<div class='warnb'>⚠ Mot de passe par défaut : choisissez-en un dans "
                       "« Accès à cette page », plus bas.</div>" : "",
                 (unsigned long)s_pkts_sent, (unsigned long)s_pkts_dropped, (unsigned long)s_pkts_overrun,
                 status, app->version, esp_ota_get_running_partition()->label,
                 c.dest_ip, c.dest_port, stream, ssid, c.led_on ? "checked" : "",
                 (unsigned)c.led_pct) < 0) {
        return httpd_resp_send_500(req);
    }
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    esp_err_t err = httpd_resp_sendstr(req, page);
    free(page);
    return err;
}

// État courant en JSON pour le rafraîchissement de la page (describe_network ne produit ni " ni \)
static esp_err_t get_status_handler(httpd_req_t *req)
{
    if (!auth_ok(req)) return ESP_OK;
    char net[96], json[448];
    describe_network(net, sizeof(net));
    // Mode pour la pastille d'état de la page
    const char *mode = s_eth_ip ? "eth" : (s_wifi == WL_STA && s_sta_up) ? "wifi" :
                       s_wifi == WL_STA ? "conn" : s_wifi == WL_AP ? "ap" : "init";
    snprintf(json, sizeof(json),
             "{\"mode\":\"%s\",\"net\":\"%s\",\"up\":%lu,\"sent\":%lu,\"lost\":%lu,\"ovr\":%lu,"
             "\"pk\":[%ld,%ld],\"clip\":%lu,\"clk\":\"%s\",\"led\":%d}",
             mode, net, (unsigned long)(esp_timer_get_time() / 1000000),
             (unsigned long)s_pkts_sent, (unsigned long)s_pkts_dropped, (unsigned long)s_pkts_overrun,
             (long)s_peak[0], (long)s_peak[1], (unsigned long)s_clips, s_clock_desc,
             (int)s_led_state);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

#define SCAN_MAX_AP 20

static int cmp_rssi_desc(const void *a, const void *b)
{
    return ((const wifi_ap_record_t *)b)->rssi - ((const wifi_ap_record_t *)a)->rssi;
}

// Échappement JSON d'un SSID (32 octets au plus, donc 64 + 1 en sortie) ; caractères de contrôle retirés
static void json_escape(char *dst, size_t size, const char *src)
{
    size_t n = 0;
    for (; *src && n + 2 < size; src++) {
        const unsigned char ch = (unsigned char)*src;
        if (ch < 0x20) continue;
        if (ch == '"' || ch == '\\') dst[n++] = '\\';
        dst[n++] = (char)ch;
    }
    dst[n] = '\0';
}

// Recherche des réseaux Wi-Fi voisins, quel que soit l'état courant :
//   Wi-Fi arrêté (Ethernet actif) : démarrage provisoire en station, puis arrêt
//   point d'accès : passage provisoire en AP + station (les clients restent connectés)
//   station en cours de connexion : tentative interrompue, network_task la relance ensuite
// Pendant la recherche (~2 s), un flux émis en Wi-Fi peut perdre quelques paquets (changements de canal).
static esp_err_t get_scan_handler(httpd_req_t *req)
{
    if (!auth_ok(req)) return ESP_OK;
    wifi_ap_record_t *rec = calloc(SCAN_MAX_AP, sizeof(*rec));
    if (rec == NULL) return httpd_resp_send_500(req);
    const wifi_scan_config_t sc = {
        .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 80, .max = 150 },     // ms par canal : ~2 s pour 13 canaux
    };
    uint16_t n = SCAN_MAX_AP;

    xSemaphoreTake(s_wifi_mtx, portMAX_DELAY);
    const wifi_role_t role = s_wifi;
    esp_err_t err = ESP_OK;
    if (role == WL_OFF) {
        err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err == ESP_OK) err = esp_wifi_start();
    } else if (role == WL_AP) {
        err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    }
    if (err == ESP_OK) {
        err = esp_wifi_scan_start(&sc, true);
        if (err == ESP_ERR_WIFI_STATE && role == WL_STA) {
            esp_wifi_disconnect();
            vTaskDelay(pdMS_TO_TICKS(200));
            err = esp_wifi_scan_start(&sc, true);
        }
    }
    if (err == ESP_OK) err = esp_wifi_scan_get_ap_records(&n, rec);
    if (err != ESP_OK) n = 0;
    if (role == WL_OFF) esp_wifi_stop();
    else if (role == WL_AP) esp_wifi_set_mode(WIFI_MODE_AP);
    xSemaphoreGive(s_wifi_mtx);

    if (err != ESP_OK) {
        free(rec);
        ESP_LOGW(TAG, "Recherche Wi-Fi impossible : %s", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Recherche Wi-Fi impossible, réessayez");
    }

    // Plus fort signal d'abord ; un SSID répété (répéteurs, mesh) n'apparaît qu'une fois
    qsort(rec, n, sizeof(*rec), cmp_rssi_desc);
    const size_t cap = SCAN_MAX_AP * 110 + 4;
    char *json = malloc(cap);
    if (json == NULL) {
        free(rec);
        return httpd_resp_send_500(req);
    }
    size_t len = 0;
    int count = 0;
    json[len++] = '[';
    for (int i = 0; i < n; i++) {
        const char *ssid = (const char *)rec[i].ssid;
        bool dup = ssid[0] == '\0';
        for (int j = 0; j < i && !dup; j++) dup = strcmp(ssid, (const char *)rec[j].ssid) == 0;
        if (dup) continue;
        char esc[65];
        json_escape(esc, sizeof(esc), ssid);
        len += snprintf(json + len, cap - len, "%s{\"s\":\"%s\",\"r\":%d,\"c\":%d,\"l\":%d}",
                        count++ ? "," : "", esc, rec[i].rssi, rec[i].primary,
                        rec[i].authmode != WIFI_AUTH_OPEN);
    }
    json[len++] = ']';
    json[len] = '\0';
    free(rec);
    ESP_LOGI(TAG, "Recherche Wi-Fi : %d réseaux", count);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t ret = httpd_resp_sendstr(req, json);
    free(json);
    return ret;
}

// LED d'état : « on=0|1 » (allumée / éteinte) et/ou « lvl=1..100 » (luminosité en %), appliqué tout de
// suite et enregistré
static esp_err_t post_led_handler(httpd_req_t *req)
{
    if (!same_origin(req) || !auth_ok(req)) return ESP_OK;
    char body[32], on[4] = "", lvl[5] = "";
    if (req->content_len <= 0 || req->content_len >= sizeof(body) ||
        recv_full(req, body, req->content_len) < 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Requête invalide");
    }
    body[req->content_len] = '\0';
    form_field(body, "on", on, sizeof(on));
    form_field(body, "lvl", lvl, sizeof(lvl));
    char *end = NULL;
    long pct = lvl[0] ? strtol(lvl, &end, 10) : 0;
    if ((!on[0] && !lvl[0]) || (on[0] && strcmp(on, "0") != 0 && strcmp(on, "1") != 0) ||
        (lvl[0] && (*end != '\0' || pct < 1 || pct > 100))) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Requête invalide");
    }
    CFG_LOCK();
    config_t c = g_cfg;
    if (on[0]) c.led_on = on[0] == '1';
    if (lvl[0]) c.led_pct = (uint8_t)pct;
    esp_err_t err = config_save_nvs(&c);
    if (err == ESP_OK) {
        g_cfg.led_on = c.led_on;
        g_cfg.led_pct = c.led_pct;
        s_led_on = c.led_on;
        s_led_pct = c.led_pct;
    }
    CFG_UNLOCK();
    if (err != ESP_OK) return httpd_resp_send_500(req);

    char msg[48];
    if (lvl[0]) snprintf(msg, sizeof(msg), "Luminosité de la LED : %u %%", (unsigned)c.led_pct);
    else        strlcpy(msg, c.led_on ? "LED allumée" : "LED éteinte", sizeof(msg));
    ESP_LOGI(TAG, "LED d'état %s, luminosité %u %%", c.led_on ? "allumée" : "éteinte", (unsigned)c.led_pct);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, msg);
}

static esp_err_t post_save_handler(httpd_req_t *req)
{
    if (!same_origin(req) || !auth_ok(req)) return ESP_OK;
    char body[1024];        // champs encodés : jusqu'à 3 octets par caractère
    if (req->content_len <= 0 || req->content_len >= sizeof(body)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Formulaire trop long");
    }
    if (recv_full(req, body, req->content_len) < 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Réception interrompue");
    }
    body[req->content_len] = '\0';

    CFG_LOCK();
    const config_t old = g_cfg;
    CFG_UNLOCK();
    config_t c = old;
    char port[8] = "", pass[65] = "";
    snprintf(port, sizeof(port), "%u", c.dest_port);
    form_field(body, "ip", c.dest_ip, sizeof(c.dest_ip));
    form_field(body, "port", port, sizeof(port));
    form_field(body, "stream", c.stream_name, sizeof(c.stream_name));
    form_field(body, "ssid", c.wifi_ssid, sizeof(c.wifi_ssid));
    form_field(body, "pass", pass, sizeof(pass));

    // Champ vide : on garde l'ancien mot de passe, sauf si le SSID change (réseau ouvert)
    if (pass[0] != '\0' || strcmp(c.wifi_ssid, old.wifi_ssid) != 0) strcpy(c.wifi_pass, pass);

    // Mot de passe de la page : changé seulement si saisi deux fois à l'identique
    char wp1[65] = "", wp2[65] = "";
    form_field(body, "wp1", wp1, sizeof(wp1));
    form_field(body, "wp2", wp2, sizeof(wp2));
    if (wp1[0] != '\0') {
        if (strlen(wp1) < 8 || strcmp(wp1, wp2) != 0) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                       "Mot de passe de la page : 8 caractères minimum, confirmation identique");
        }
        strcpy(c.web_pass, wp1);
    }

    struct in_addr ip;
    long p = strtol(port, NULL, 10);
    size_t pass_len = strlen(c.wifi_pass);
    if (inet_pton(AF_INET, c.dest_ip, &ip) != 1 || p < 1 || p > 65535 ||
        c.stream_name[0] == '\0' || (pass_len > 0 && pass_len < 8)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "Valeur invalide (IP, port, nom ou mot de passe)");
    }
    c.dest_port = (uint16_t)p;

    bool wifi_changed = strcmp(c.wifi_ssid, old.wifi_ssid) != 0 ||
                        strcmp(c.wifi_pass, old.wifi_pass) != 0;
    CFG_LOCK();
    esp_err_t err = config_save_nvs(&c);
    if (err == ESP_OK) {
        g_cfg = c;
        publish_target();
    }
    CFG_UNLOCK();
    if (err != ESP_OK) return httpd_resp_send_500(req);

    // Texte brut : affiché tel quel par la page (enregistrement sans rechargement)
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    if (wifi_changed) {
        httpd_resp_sendstr(req, "Paramètres enregistrés : redémarrage pour appliquer le Wi-Fi…");
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_restart();
    }
    return httpd_resp_sendstr(req, "Paramètres enregistrés");
}

// Reçoit le fichier .bin brut (corps de la requête) et l'écrit dans l'emplacement OTA inactif.
// Le flux audio continue pendant l'envoi ; quelques pertes sont possibles pendant l'effacement de la flash.
static esp_err_t post_update_handler(httpd_req_t *req)
{
    if (!same_origin(req) || !auth_ok(req)) return ESP_OK;
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Aucun emplacement OTA (table de partitions)");
    }
    if (req->content_len == 0 || req->content_len > part->size) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Taille de fichier invalide");
    }

    char *buf = malloc(OTA_BUF_LEN);
    if (buf == NULL) return httpd_resp_send_500(req);

    ESP_LOGI(TAG, "OTA : réception de %u octets vers %s", (unsigned)req->content_len, part->label);
    s_ota_active = true;
    esp_ota_handle_t ota = 0;
    const char *fail = NULL;
    size_t remaining = req->content_len;
    bool first = true;

    while (remaining > 0) {
        int r = recv_full(req, buf, MIN(remaining, OTA_BUF_LEN));     // blocs pleins de 4 Ko
        if (r <= 0) { fail = "Réception interrompue"; break; }

        if (first) {
            first = false;
            // Refuse un firmware d'un autre projet avant d'effacer quoi que ce soit
            const size_t desc_off = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
            if ((size_t)r < desc_off + sizeof(esp_app_desc_t)) { fail = "Fichier trop court"; break; }
            const esp_app_desc_t *nd = (const esp_app_desc_t *)(buf + desc_off);
            if (nd->magic_word != ESP_APP_DESC_MAGIC_WORD ||
                strncmp(nd->project_name, esp_app_get_description()->project_name, sizeof(nd->project_name)) != 0) {
                fail = "Ce fichier n'est pas un firmware vban_tx";
                break;
            }
            ESP_LOGI(TAG, "OTA : version %s", nd->version);
            if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) {
                ota = 0;
                fail = "Impossible de préparer la flash";
                break;
            }
        }
        if (esp_ota_write(ota, buf, r) != ESP_OK) { fail = "Erreur d'écriture (image invalide ?)"; break; }
        remaining -= r;
    }
    free(buf);

    if (fail == NULL) {
        esp_err_t err = esp_ota_end(ota);       // vérifie l'image complète (puce, somme de contrôle, SHA-256)
        ota = 0;
        if (err == ESP_ERR_OTA_VALIDATE_FAILED) fail = "Image corrompue ou incompatible";
        else if (err != ESP_OK) fail = "Erreur de finalisation";
        else if (esp_ota_set_boot_partition(part) != ESP_OK) fail = "Impossible de changer de partition";
    }
    if (ota) esp_ota_abort(ota);
    if (fail) {
        s_ota_active = false;
        led_event(C_RED, 3000);
        ESP_LOGE(TAG, "OTA échouée : %s", fail);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, fail);
    }

    s_ota_active = false;
    led_event(C_VIOLET, 5000);      // violet fixe jusqu'au redémarrage
    ESP_LOGW(TAG, "OTA réussie : redémarrage sur %s", part->label);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "Mise à jour réussie, redémarrage... (la page se rechargera)");
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
    return ESP_OK;
}

static void start_web_server(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.core_id = 0;
    cfg.task_priority = 4;
    cfg.stack_size = 6144;
    cfg.lru_purge_enable = true;

    httpd_handle_t srv = NULL;
    ESP_ERROR_CHECK(httpd_start(&srv, &cfg));
    const httpd_uri_t get  = { .uri = "/",     .method = HTTP_GET,  .handler = get_root_handler };
    const httpd_uri_t post = { .uri = "/save", .method = HTTP_POST, .handler = post_save_handler };
    ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &get));
    ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &post));
    const httpd_uri_t update = { .uri = "/update", .method = HTTP_POST, .handler = post_update_handler };
    ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &update));
    const httpd_uri_t status = { .uri = "/status", .method = HTTP_GET, .handler = get_status_handler };
    ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &status));
    const httpd_uri_t scan = { .uri = "/scan", .method = HTTP_GET, .handler = get_scan_handler };
    ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &scan));
    const httpd_uri_t led = { .uri = "/led", .method = HTTP_POST, .handler = post_led_handler };
    ESP_ERROR_CHECK(httpd_register_uri_handler(srv, &led));
}

// ============================================================================
// 5. ACQUISITION I2S (CORE 1) -> FILE -> ÉMISSION VBAN (CORE 1)
// ============================================================================
// Pas de __attribute__((packed)) : tous les champs sont déjà alignés naturellement (vérifié ci-dessous).
// Sur Xtensa, un struct packed force des accès octet par octet, ce qui ralentit la conversion des échantillons.
typedef struct {
    char     vban[4];
    uint8_t  format_SR;
    uint8_t  format_nbs;
    uint8_t  format_nbc;
    uint8_t  format_bit;
    char     streamname[16];
    uint32_t nuFrame;
} vban_header_t;

typedef struct {
    vban_header_t hdr;
#if VBAN_BITS == 24
    uint8_t       data[SAMPLES_PER_PACKET * 2 * 3];     // 24 bits petit-boutiste, G puis D
#else
    int16_t       data[SAMPLES_PER_PACKET * 2];
#endif
} vban_packet_t;

_Static_assert(sizeof(vban_header_t) == 28, "en-tête VBAN : 28 octets");
_Static_assert(offsetof(vban_header_t, nuFrame) == 24, "en-tête VBAN : nuFrame à l'octet 24");
_Static_assert(sizeof(vban_packet_t) == 28 + SAMPLES_PER_PACKET * 2 * BYTES_PER_SAMPLE, "paquet VBAN sans bourrage");
_Static_assert(SAMPLES_PER_PACKET * 2 * BYTES_PER_SAMPLE <= 1436, "données VBAN : 1436 octets au plus");

static i2s_chan_handle_t rx_handle = NULL;

// Pool de paquets circulant par pointeurs entre les deux tâches (aucune copie de 1 Ko dans les files)
static vban_packet_t s_pool[PKT_POOL_LEN];
static QueueHandle_t g_free_q;          // tampons libres
static QueueHandle_t g_ready_q;         // paquets prêts à partir

static void init_packet_pool(void)
{
    g_free_q  = xQueueCreate(PKT_POOL_LEN, sizeof(vban_packet_t *));
    g_ready_q = xQueueCreate(PKT_POOL_LEN, sizeof(vban_packet_t *));
    assert(g_free_q && g_ready_q);
    for (int i = 0; i < PKT_POOL_LEN; i++) {
        vban_packet_t *p = &s_pool[i];
        memcpy(p->hdr.vban, "VBAN", 4);
        p->hdr.format_SR  = VBAN_SR_INDEX;              // sous-protocole audio (bits 5-7 = 0) + index de fréquence
        p->hdr.format_nbs = SAMPLES_PER_PACKET - 1;
        p->hdr.format_nbc = 2 - 1;                      // stéréo
        p->hdr.format_bit = VBAN_FMT_BIT;               // PCM 16 ou 24 bits
        xQueueSend(g_free_q, &p, 0);
    }
}

// Compte les changements d'état d'une entrée pendant `us` microsecondes, par lecture en boucle.
// Tirage vers le bas pendant la mesure : une ligne en l'air (WM8782S esclave) reste à 0.
// Une horloge de plusieurs MHz, sous-échantillonnée, change d'état presque à chaque lecture.
static uint32_t count_toggles(gpio_num_t pin, int64_t us)
{
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(20);
    uint32_t n = 0;
    int last = gpio_get_level(pin);
    const int64_t end = esp_timer_get_time() + us;
    while (esp_timer_get_time() < end) {
        const int l = gpio_get_level(pin);
        n += (l != last);
        last = l;
    }
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    return n;
}

// Démarre l'I2S selon l'horloge présente. Sans aucune horloge, ne démarre rien et renvoie false : avec une
// source externe absente, i2s_channel_enable() attendrait indéfiniment un premier front (blocage constaté).
static bool init_i2s_wm8782(bool log_absence)
{
    // LRCK actif = WM8782S maître (M/S fixée sur la carte). Cinq essais sur ~0,5 s laissent à l'ADC le
    // temps de démarrer ; ce n'est qu'en l'absence de LRCK que l'ESP32 pilotera lui-même BICK et LRCK.
    bool adc_master = false;
    for (int i = 0; i < 5 && !adc_master; i++) {
        adc_master = count_toggles(I2S_WS_IO, 20000) > 100;     // ~3800 changements attendus à 96 kHz
        if (!adc_master) vTaskDelay(pdMS_TO_TICKS(100));
    }
    const bool xtal_seen = count_toggles(I2S_MCLK_IO, 2000) > 100;
    if (!adc_master && !xtal_seen) {
        snprintf(s_clock_desc, sizeof(s_clock_desc), "AUCUNE HORLOGE : relier 24.576MHz à MCLK et à GPIO4");
        if (log_absence) ESP_LOGE(TAG, "I2S : %s (nouvel essai toutes les 2 s)", s_clock_desc);
        return false;
    }

    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, adc_master ? I2S_ROLE_SLAVE : I2S_ROLE_MASTER);
    chan.dma_desc_num = I2S_DMA_DESC_NUM;
    chan.dma_frame_num = SAMPLES_PER_PACKET;    // un descripteur DMA = un paquet VBAN
    ESP_ERROR_CHECK(i2s_new_channel(&chan, NULL, &rx_handle));

    i2s_std_config_t std = {
        // BCLK = 64 fs (deux créneaux de 32 bits) dans les deux cas : c'est aussi ce que produit
        // le WM8782S maître (MCLK / 4 en 256 fs, MCLK / 2 en 128 fs)
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        // Format I2S, 24 bits utiles cadrés à gauche dans des créneaux de 32 bits
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_MCLK_IO,
            .bclk = I2S_BCLK_IO,
            .ws   = I2S_WS_IO,
            .dout = I2S_GPIO_UNUSED,
            .din  = I2S_DIN_IO,
        },
    };
    if (adc_master) {
        // ESP32 esclave : BICK et LRCK en entrée, GPIO4 inutilisée. L'horloge interne ne sert qu'à
        // échantillonner BICK (le pilote la fixe à 8 x BICK, soit 98 MHz à 192 kHz : la PLL 160 MHz ne
        // suffit pas, d'où la 240 MHz) ; sa gigue n'affecte pas la conversion, cadencée par le quartz.
        std.clk_cfg.clk_src = I2S_CLK_SRC_PLL_240M;
        std.gpio_cfg.mclk = I2S_GPIO_UNUSED;
        snprintf(s_clock_desc, sizeof(s_clock_desc), "quartz 24,576 MHz, WM8782S maître");
    } else {
        // ESP32 maître cadencé par le quartz de la carte (entrée GPIO4) : BICK = quartz / 4 et
        // LRCK = quartz / 256 par division entière, synchrones du MCLK reçu par le WM8782S esclave
        std.clk_cfg.clk_src = I2S_CLK_SRC_EXTERNAL;
        std.clk_cfg.ext_clk_freq_hz = ADC_XTAL_HZ;
        std.clk_cfg.mclk_multiple = (i2s_mclk_multiple_t)(ADC_XTAL_HZ / SAMPLE_RATE);
        std.gpio_cfg.invert_flags.mclk_inv = I2S_MCLK_INVERT;
        snprintf(s_clock_desc, sizeof(s_clock_desc), "quartz 24,576 MHz via GPIO4, WM8782S esclave");
    }
    ESP_LOGI(TAG, "I2S : %s, %d Hz", s_clock_desc, SAMPLE_RATE);
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle, &std));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));
    return true;
}

// Vérifie une fois, sur ~2 s de capture, que la fréquence réelle est bien SAMPLE_RATE (réglage FSAMPEN de
// la carte, quartz d'une autre valeur...) : le récepteur VBAN croirait sinon à une autre fréquence
static void check_sample_rate(uint32_t frames, int64_t elapsed_us)
{
    const uint32_t fs = (uint32_t)((int64_t)frames * 1000000 / elapsed_us);
    const size_t len = strlen(s_clock_desc);
    if (fs < SAMPLE_RATE * 97 / 100 || fs > SAMPLE_RATE * 103 / 100) {
        ESP_LOGE(TAG, "Fréquence mesurée %lu Hz au lieu de %d : vérifier FSAMPEN sur la carte ADC",
                 (unsigned long)fs, SAMPLE_RATE);
        snprintf(s_clock_desc + len, sizeof(s_clock_desc) - len, " ; ERREUR %lu\u00a0Hz", (unsigned long)fs);
    } else {
        ESP_LOGI(TAG, "Fréquence mesurée : %lu Hz", (unsigned long)fs);
        snprintf(s_clock_desc + len, sizeof(s_clock_desc) - len, " ; %lu\u00a0Hz", (unsigned long)fs);   // espace insécable
    }
}

// Ne fait que lire l'I2S et empiler : ne doit jamais attendre le réseau
static void i2s_capture_task(void *arg)
{
    static int32_t i2s_buf[SAMPLES_PER_PACKET * 2];     // hors de la pile

    // Démarrage ici et non dans app_main : sans carte ADC le reste (réseau, page web) fonctionne, et la
    // carte peut être branchée plus tard (détection toutes les 2 s ; la LED clignote en rouge en attendant)
    for (bool first = true; !init_i2s_wm8782(first); first = false) {
        s_peak[0] = s_peak[1] = 0;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    uint32_t frame = 0;
    int32_t win_pk_l = 0, win_pk_r = 0;     // crêtes de la fenêtre du vumètre en cours
    int win_pkts = 0;
    uint32_t read_fails = 0;
    int64_t rate_t0 = 0;                    // contrôle de la fréquence réelle
    uint32_t rate_frames = 0;
    bool rate_checked = false;
    while (1) {
        size_t bytes = 0;
        if (i2s_channel_read(rx_handle, i2s_buf, sizeof(i2s_buf), &bytes, pdMS_TO_TICKS(100)) != ESP_OK ||
            bytes != sizeof(i2s_buf)) {
            // Horloge absente ou perdue : vumètre à zéro pour que la LED signale l'ADC muet ;
            // un message toutes les 5 s au plus
            s_peak[0] = s_peak[1] = 0;
            if (read_fails++ % 50 == 0) {
                ESP_LOGW(TAG, "Lecture I2S incomplète (%u octets) : vérifier 24.576MHz -> MCLK et GPIO4, "
                         "BICK, LRCK", (unsigned)bytes);
            }
            continue;
        }
        read_fails = 0;
        if (!rate_checked) {
            const int64_t t = esp_timer_get_time();
            if (rate_t0 == 0) {
                rate_t0 = t;                // départ après la première lecture complète
            } else {
                rate_frames += SAMPLES_PER_PACKET;
                if (t - rate_t0 >= 2000000) {
                    check_sample_rate(rate_frames, t - rate_t0);
                    rate_checked = true;
                }
            }
        }
        const uint32_t nu = frame++;    // avance même si le paquet est perdu : le récepteur voit le trou

        vban_packet_t *pkt;
        if (xQueueReceive(g_free_q, &pkt, 0) != pdTRUE) {   // tous les tampons attendent le réseau
            s_pkts_overrun++;
            continue;
        }
        // 24 bits utiles cadrés à gauche sur 32. Même boucle : crêtes et saturations du vumètre.
        int32_t pk_l = win_pk_l, pk_r = win_pk_r;
        uint32_t clips = 0;
        for (int i = 0; i < SAMPLES_PER_PACKET * 2; i += 2) {
            const int32_t l = i2s_buf[i] >> 8, r = i2s_buf[i + 1] >> 8;    // 24 bits signés
            const int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
            pk_l = MAX(pk_l, al);
            pk_r = MAX(pk_r, ar);
            clips += (al >= CLIP_LEVEL_24) + (ar >= CLIP_LEVEL_24);
#if VBAN_BITS == 24
            // Transmis tels quels : toute la résolution du WM8782S, aucun arrondi
            uint8_t *d = &pkt->data[i * 3];
            d[0] = (uint8_t)l; d[1] = (uint8_t)(l >> 8); d[2] = (uint8_t)(l >> 16);
            d[3] = (uint8_t)r; d[4] = (uint8_t)(r >> 8); d[5] = (uint8_t)(r >> 16);
#else
            // 16 bits arrondis au plus proche (la troncature introduirait un biais de -0,5 LSB) ; seul le
            // maximum positif peut déborder. Le bruit analogique du WM8782S dépasse le pas 16 bits : pas de dither.
            const int32_t sl = (l + 128) >> 8, sr = (r + 128) >> 8;
            pkt->data[i]     = (int16_t)(sl > INT16_MAX ? INT16_MAX : sl);
            pkt->data[i + 1] = (int16_t)(sr > INT16_MAX ? INT16_MAX : sr);
#endif
        }
        pkt->hdr.nuFrame = nu;
        if (clips) s_clips += clips;
        if (++win_pkts >= PEAK_WINDOW_PKTS) {
            s_peak[0] = pk_l;
            s_peak[1] = pk_r;
            pk_l = pk_r = 0;
            win_pkts = 0;
        }
        win_pk_l = pk_l;
        win_pk_r = pk_r;
        xQueueSend(g_ready_q, &pkt, 0);     // ne peut pas échouer : la file contient tout le pool
    }
}

static void vban_send_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Création du socket impossible");
        vTaskDelete(NULL);
    }
    const int tos = 0xB8;           // priorité QoS (WMM voix en Wi-Fi)
    setsockopt(sock, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
    const int on = 1;               // autorise une adresse de diffusion (ex. 192.168.1.255)
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));

    stream_target_t target = {0};

    while (1) {
        vban_packet_t *pkt;
        if (xQueueReceive(g_ready_q, &pkt, portMAX_DELAY) != pdTRUE) continue;
        xQueueReceive(g_target_q, &target, 0);      // nouvelle cible éventuelle

        bool ok = false;
        if (net_ready()) {          // pas d'adresse : inutile de solliciter la pile IP
            memcpy(pkt->hdr.streamname, target.name, sizeof(pkt->hdr.streamname));
            for (int attempt = 0; attempt < 4; attempt++) {
                if (sendto(sock, pkt, sizeof(*pkt), 0, (struct sockaddr *)&target.addr,
                           sizeof(target.addr)) == (ssize_t)sizeof(*pkt)) {
                    ok = true;
                    break;
                }
                // Tampons Wi-Fi/lwIP pleins : courte pause (1 ms) puis nouvel essai ; autre erreur : abandon
                if (errno != ENOMEM) break;
                vTaskDelay(1);
            }
        }
        if (ok) s_pkts_sent++; else s_pkts_dropped++;
        xQueueSend(g_free_q, &pkt, 0);  // rend le tampon à la capture
    }
}

// ============================================================================
// 6. LED D'ÉTAT RGB (CORE 0)
// ============================================================================
// Par ordre de priorité (la première condition vraie l'emporte) :
//   violet clignotant rapide   mise à jour du firmware en cours (violet fixe : réussie, redémarrage)
//   rouge fixe 3 s             mise à jour refusée ou échouée
//   blanc fixe 2 s             mot de passe de la page web rétabli (bouton BOOT 5 s)
//   blanc clignotant rapide    bouton BOOT enfoncé
//   rouge clignotant rapide    WM8782S muet : aucun signal depuis 2 s (DOUT, MCLK, alimentation, M/S)
//   éclair rouge               écrêtage : niveau d'entrée trop fort (rouge continu si saturation permanente)
//   éclair jaune               paquets perdus alors que le réseau est connecté
//   vert fixe                  Ethernet connecté, flux émis
//   vert clignotant lent       câble Ethernet branché, attente d'une adresse (DHCP)
//   bleu fixe                  Wi-Fi connecté, flux émis
//   bleu clignotant lent       connexion Wi-Fi en cours
//   orange clignotant lent     point d'accès de configuration VBAN-TX-SETUP (http://192.168.4.1)
//   blanc fixe                 démarrage, recherche du réseau
// Même ordre que led_state_t et que la légende de la page web, qui surligne l'état courant.
// LED éteinte depuis la page : seuls l'appui sur BOOT et la confirmation qui suit l'allument encore.
// Luminosité réglable depuis la page (LED_PCT_DEFAULT au départ), sauf l'éclair d'écrêtage, toujours
// au maximum du curseur (LED_PCT_MAX_POWER % de la puissance) : il doit se voir même LED réglée au plus bas.
static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_led_enc = NULL;

static esp_err_t led_init(void)
{
    const rmt_tx_channel_config_t ch = {
        .gpio_num = LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,      // 1 pas = 0,1 µs
        .mem_block_symbols = 48,                // 24 bits par LED : tient dans un bloc
        .trans_queue_depth = 2,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&ch, &s_led_chan), TAG, "canal RMT");
    // Codage WS2812 : bit 0 = 0,3 µs haut + 0,9 µs bas ; bit 1 = 0,9 µs haut + 0,3 µs bas
    const rmt_bytes_encoder_config_t enc = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },
        .flags.msb_first = 1,
    };
    ESP_RETURN_ON_ERROR(rmt_new_bytes_encoder(&enc, &s_led_enc), TAG, "encodeur RMT");
    return rmt_enable(s_led_chan);
}

// Niveau sur 255 pour une position du curseur en % : 100 % -> LED_PCT_MAX_POWER % de la puissance
// (128/255), 10 % -> 13/255, 1 % -> 1/255 (la LED reste visible)
static inline uint32_t led_level(uint8_t pct)
{
    return (pct * 255U * LED_PCT_MAX_POWER + 5000) / 10000;
}

static void led_write(uint32_t rgb, uint32_t level)
{
    static uint8_t grb[3];          // doit rester valide pendant l'émission
    grb[0] = ((rgb >> 8) & 0xFF) * level / 255;
    grb[1] = ((rgb >> 16) & 0xFF) * level / 255;
    grb[2] = (rgb & 0xFF) * level / 255;
    const rmt_transmit_config_t tx = { .loop_count = 0 };
    if (rmt_transmit(s_led_chan, s_led_enc, grb, sizeof(grb), &tx) == ESP_OK) {
        rmt_tx_wait_all_done(s_led_chan, pdMS_TO_TICKS(10));
    }
}

// Vrai tant que l'instant `until` n'est pas atteint (insensible au débordement du compteur de ticks)
static inline bool before(TickType_t now, TickType_t until)
{
    return (int32_t)(until - now) > 0;
}

static void status_led_task(void *arg)
{
    uint32_t last_clips = s_clips, last_loss = s_pkts_dropped + s_pkts_overrun;
    uint32_t flash_rgb = C_OFF, shown = 0xFFFFFFFF, shown_level = 0;   // force le premier affichage
    TickType_t flash_until = 0;
    TickType_t heard_at = xTaskGetTickCount();          // dernier signal non nul du WM8782S

    while (1) {
        const TickType_t now = xTaskGetTickCount();
        const uint32_t ms = pdTICKS_TO_MS(now);
        const bool fast = (ms / 125) & 1;               // 4 Hz
        const bool slow = (ms / 500) & 1;               // 1 Hz
        const bool streaming = s_eth_ip || (s_wifi == WL_STA && s_sta_up);

        // Éclairs : écrêtage prioritaire sur les pertes
        const uint32_t clips = s_clips, loss = s_pkts_dropped + s_pkts_overrun;
        if (clips != last_clips) {
            flash_rgb = C_RED;
            flash_until = now + pdMS_TO_TICKS(200);
        } else if (streaming && loss != last_loss && !before(now, flash_until)) {
            flash_rgb = C_YELLOW;
            flash_until = now + pdMS_TO_TICKS(200);
        }
        last_clips = clips;
        last_loss = loss;

        if (s_peak[0] != 0 || s_peak[1] != 0) heard_at = now;
        // Délai de grâce au démarrage : l'I2S n'est lancé qu'après le réseau et le serveur web
        const bool adc_mute = ms > 5000 && now - heard_at > pdMS_TO_TICKS(LED_MUTE_MS);

        uint32_t c;
        led_state_t st;
        if (s_ota_active)                        { c = fast ? C_VIOLET : C_OFF; st = LS_OTA; }
        else if (before(now, s_led_evt_until))   { c = s_led_evt_rgb;
                                                   st = c == C_WHITE ? LS_PWD : c == C_RED ? LS_OTA_FAIL : LS_OTA_OK; }
        else if (s_btn_held)                     { c = fast ? C_WHITE : C_OFF;  st = LS_BTN; }
        else if (adc_mute)                       { c = fast ? C_RED : C_OFF;    st = LS_MUTE; }
        else if (before(now, flash_until))       { c = flash_rgb; st = c == C_RED ? LS_CLIP : LS_LOSS; }
        else if (s_eth_ip)                       { c = C_GREEN;                 st = LS_ETH; }
        else if (s_wifi == WL_STA && s_sta_up)   { c = C_BLUE;                  st = LS_WIFI; }
        else if (s_wifi == WL_STA)               { c = slow ? C_BLUE : C_OFF;   st = LS_WIFI_CONN; }
        else if (s_wifi == WL_AP)                { c = slow ? C_ORANGE : C_OFF; st = LS_AP; }
        else if (s_eth_link)                     { c = slow ? C_GREEN : C_OFF;  st = LS_ETH_WAIT; }
        else                                     { c = C_WHITE;                 st = LS_BOOT; }
        s_led_state = st;
        if (!s_led_on && st != LS_BTN && st != LS_PWD) c = C_OFF;

        const uint32_t level = led_level(st == LS_CLIP ? 100 : s_led_pct);
        if (c != shown || level != shown_level) {      // n'émet que les changements
            led_write(c, level);
            shown = c;
            shown_level = level;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// ============================================================================
// 7. POINT D'ENTRÉE
// ============================================================================
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    s_cfg_mtx = xSemaphoreCreateMutex();
    s_wifi_mtx = xSemaphoreCreateMutex();
    assert(s_cfg_mtx && s_wifi_mtx);
    config_load_nvs();
    s_led_on = g_cfg.led_on;
    s_led_pct = g_cfg.led_pct;
    // LED tôt pour signaler le démarrage ; facultative : l'émetteur fonctionne sans
    if (led_init() == ESP_OK) {
        led_write(s_led_on ? C_WHITE : C_OFF, led_level(s_led_pct));
        xTaskCreatePinnedToCore(status_led_task, "led", 3072, NULL, 3, NULL, 0);
    } else {
        ESP_LOGW(TAG, "LED d'état indisponible");
    }

    g_target_q = xQueueCreate(1, sizeof(stream_target_t));
    assert(g_target_q);
    publish_target();
    init_packet_pool();

    init_network();
    start_web_server();
    xTaskCreatePinnedToCore(i2s_capture_task, "i2s_cap",  4096, NULL, 20, NULL, 1);    // démarre l'I2S
    xTaskCreatePinnedToCore(vban_send_task,   "vban_tx",  4096, NULL, 19, NULL, 1);
    xTaskCreatePinnedToCore(network_task,     "net_sup",  4096, NULL, 5,  NULL, 0);
}