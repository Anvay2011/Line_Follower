/*
 * xiao_classifier_stream.ino  — OPTIMISED VERSION
 * ─────────────────────────────────────────────────────────────────────────────
 * XIAO ESP32S3 Sense — Live MJPEG stream + TFLite AI classification
 *
 * Board settings:
 *   Board            : XIAO_ESP32S3
 *   Partition Scheme : Maximum APP (7.9MB No OTA/No FS)
 *   PSRAM            : OPI PSRAM
 *   CPU Frequency    : 240 MHz
 *   Flash Size       : 8MB (64Mb)
 *   USB CDC On Boot  : Enabled
 *
 * Library: TensorFlowLite_ESP32 (Library Manager)
 */

#define WIFI_SSID     "Testing"
#define WIFI_PASSWORD "123456789"

// ── TFLite ────────────────────────────────────────────────────────────────────
#include <TensorFlowLite_ESP32.h>
#include "tensorflow/lite/micro/micro_error_reporter.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/schema/schema_generated.h"

// ── Project ───────────────────────────────────────────────────────────────────
#include "model_settings.h"
#include "person_detect_model_data.h"

// ── ESP32 ─────────────────────────────────────────────────────────────────────
#include "esp_camera.h"
#include "img_converters.h"
#include <WiFi.h>
#include <WebServer.h>

// ─── XIAO ESP32S3 Sense pin map ───────────────────────────────────────────────
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

// ─── TFLite ───────────────────────────────────────────────────────────────────
static constexpr size_t kTensorArenaSize = 300 * 1024;
static uint8_t*                          tensor_arena  = nullptr;
static tflite::MicroErrorReporter        micro_error_reporter;
static tflite::ErrorReporter*            error_reporter = nullptr;
static const tflite::Model*              tfl_model      = nullptr;
static tflite::MicroInterpreter*         interpreter    = nullptr;
static TfLiteTensor*                     tfl_input      = nullptr;
static tflite::MicroMutableOpResolver<6> resolver;

// ─── Shared results ───────────────────────────────────────────────────────────
static SemaphoreHandle_t results_mutex;
static float g_scores[9]    = {0};
static int   g_top_idx       = 0;
static char  g_top_label[16] = "starting...";

// ─── Web server ───────────────────────────────────────────────────────────────
static WebServer server(80);

// ─────────────────────────────────────────────────────────────────────────────
// HTML page
// ─────────────────────────────────────────────────────────────────────────────
static const char INDEX_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>XIAO Classifier</title>
  <style>
    *{box-sizing:border-box;margin:0;padding:0}
    body{background:#111;color:#eee;font-family:'Segoe UI',sans-serif;
         display:flex;flex-direction:column;align-items:center;padding:16px;gap:14px}
    h1{font-size:1.1rem;color:#4fc3f7;letter-spacing:1px}
    #wrap{position:relative;display:inline-block;
          border:2px solid #4fc3f7;border-radius:8px;overflow:hidden}
    #stream{display:block;width:320px}
    #overlay{position:absolute;bottom:8px;left:0;right:0;text-align:center;pointer-events:none}
    #top-label{font-size:1.6rem;font-weight:bold;color:#fff;
               text-shadow:0 0 10px #000,0 0 4px #000}
    #conf{font-size:0.9rem;color:#b2ebf2}
    #bars{width:320px}
    .row{display:flex;align-items:center;gap:8px;margin-bottom:5px}
    .lbl{width:36px;font-size:.72rem;color:#aaa;text-align:right;flex-shrink:0}
    .bg{flex:1;background:#333;border-radius:4px;height:13px;overflow:hidden}
    .fill{height:100%;background:#4fc3f7;border-radius:4px;transition:width .15s}
    .fill.top{background:#00e676}
    .val{width:40px;font-size:.7rem;color:#ccc;flex-shrink:0}
    #fps{font-size:.7rem;color:#555;align-self:flex-end}
  </style>
</head>
<body>
  <h1>XIAO ESP32S3 — AI Classifier</h1>
  <div id="wrap">
    <img id="stream" src="/stream">
    <div id="overlay">
      <div id="top-label">—</div>
      <div id="conf"></div>
    </div>
  </div>
  <div id="bars"></div>
  <div id="fps"></div>

  <script>
    const LABELS = ["A","AB","AC","ALL","B","C","D","LINE","NONE"];
    const bars = document.getElementById('bars');
    LABELS.forEach(l => {
      bars.innerHTML +=
        `<div class="row">
          <span class="lbl">${l}</span>
          <div class="bg"><div class="fill" id="b${l}" style="width:0%"></div></div>
          <span class="val" id="v${l}">0%</span>
        </div>`;
    });

    let lastFetch = Date.now();
    async function poll() {
      try {
        const r = await fetch('/results');
        const d = await r.json();
        document.getElementById('top-label').textContent = d.top;
        document.getElementById('conf').textContent =
          (d.scores[d.top_idx]*100).toFixed(1)+'%';
        LABELS.forEach((l,i) => {
          const p = (d.scores[i]*100).toFixed(1);
          const b = document.getElementById('b'+l);
          b.style.width = p+'%';
          b.className = 'fill'+(i===d.top_idx?' top':'');
          document.getElementById('v'+l).textContent = p+'%';
        });
        const now = Date.now();
        document.getElementById('fps').textContent = 'poll: '+(now-lastFetch)+'ms';
        lastFetch = now;
      } catch(e){}
      setTimeout(poll, 250);
    }
    poll();
  </script>
</body>
</html>
)rawhtml";

// ─────────────────────────────────────────────────────────────────────────────
// Camera init — hardware JPEG mode
// ─────────────────────────────────────────────────────────────────────────────
static bool initCamera() {
  camera_config_t cfg;
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk     = XCLK_GPIO_NUM;
  cfg.pin_pclk     = PCLK_GPIO_NUM;
  cfg.pin_vsync    = VSYNC_GPIO_NUM;
  cfg.pin_href     = HREF_GPIO_NUM;
  cfg.pin_sscb_sda = SIOD_GPIO_NUM;
  cfg.pin_sscb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn     = PWDN_GPIO_NUM;
  cfg.pin_reset    = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = FRAMESIZE_QVGA;
  cfg.jpeg_quality = 8;
  cfg.fb_count     = 3;
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&cfg) != ESP_OK) return false;

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_aec2(s, 1); s->set_gain_ctrl(s, 1);
    s->set_whitebal(s, 1); s->set_awb_gain(s, 1);
    s->set_lenc(s, 1); s->set_raw_gma(s, 1);
    s->set_bpc(s, 0);  s->set_wpc(s, 1);
  }
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// RGB565 → 96×96 INT8 grayscale (for TFLite input)
// ─────────────────────────────────────────────────────────────────────────────
static IRAM_ATTR void rgb565ToInput(const uint8_t* rgb, int sw, int sh, int8_t* dst) {
  const int dw = 96, dh = 96;
  int crop = (sw < sh) ? sw : sh;
  int ox = (sw - crop) / 2, oy = (sh - crop) / 2;

  for (int dy = 0; dy < dh; dy++) {
    int sy = oy + (dy * crop) / dh;
    int8_t* drow = dst + dy * dw;
    for (int dx = 0; dx < dw; dx++) {
      int sx = ox + (dx * crop) / dw;
      int idx = (sy * sw + sx) * 2;
      uint16_t px = ((uint16_t)rgb[idx] << 8) | rgb[idx + 1];
      uint8_t r = ((px >> 11) & 0x1F) << 3;
      uint8_t g = ((px >>  5) & 0x3F) << 2;
      uint8_t b = ( px        & 0x1F) << 3;
      uint8_t gray = (uint8_t)((77 * r + 150 * g + 29 * b) >> 8);
      drow[dx] = (int8_t)((int)gray - 128);
    }
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// Inference task — Core 0, every 400 ms
// Stack set to 32768 bytes — jpg2rgb565 needs large stack during JPEG decode
// ─────────────────────────────────────────────────────────────────────────────
static void inferenceTask(void* /*param*/) {
  const size_t rgb_size = 320 * 240 * 2;
  uint8_t* rgb_buf = (uint8_t*)ps_malloc(rgb_size);
  if (!rgb_buf) {
    Serial.println("[Inference] ps_malloc for RGB buf failed!");
    vTaskDelete(nullptr);
  }

  for (;;) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }

    bool ok = jpg2rgb565(fb->buf, fb->len, rgb_buf, JPG_SCALE_NONE);
    int fw = fb->width, fh = fb->height;
    esp_camera_fb_return(fb);

    if (ok) {
      rgb565ToInput(rgb_buf, fw, fh, tfl_input->data.int8);

      if (interpreter->Invoke() == kTfLiteOk) {
        TfLiteTensor* out = interpreter->output(0);
        const float scale = out->params.scale;
        const int   zp    = out->params.zero_point;

        xSemaphoreTake(results_mutex, portMAX_DELAY);
        float top = -1e9f;
        for (int i = 0; i < kCategoryCount; i++) {
          float s;
          if      (out->type == kTfLiteUInt8) s = (out->data.uint8[i] - zp) * scale;
          else if (out->type == kTfLiteInt8)  s = (out->data.int8[i]  - zp) * scale;
          else                                s = out->data.f[i];
          g_scores[i] = s;
          if (s > top) { top = s; g_top_idx = i; }
        }
        strncpy(g_top_label, kCategoryLabels[g_top_idx], sizeof(g_top_label)-1);
        xSemaphoreGive(results_mutex);
      }
    }

    // ── Fixed: simple delay instead of vTaskDelayUntil ───────────────────
    vTaskDelay(pdMS_TO_TICKS(400));
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// Web handlers
// ─────────────────────────────────────────────────────────────────────────────
static void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

static void handleResults() {
  xSemaphoreTake(results_mutex, portMAX_DELAY);
  String j = "{\"top\":\"";
  j += g_top_label;
  j += "\",\"top_idx\":";
  j += g_top_idx;
  j += ",\"scores\":[";
  for (int i = 0; i < kCategoryCount; i++) {
    j += String(g_scores[i], 4);
    if (i < kCategoryCount-1) j += ',';
  }
  j += "]}";
  xSemaphoreGive(results_mutex);
  server.send(200, "application/json", j);
}

static void handleStream() {
  WiFiClient client = server.client();
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: multipart/x-mixed-replace; boundary=frame");
  client.println("Access-Control-Allow-Origin: *");
  client.println();

  while (client.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) continue;
    client.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
    client.write(fb->buf, fb->len);
    client.print("\r\n");
    esp_camera_fb_return(fb);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== XIAO ESP32S3 — Classifier + Stream ===");

  if (!initCamera()) {
    Serial.println("ERROR: Camera init failed!"); while(true) delay(1000);
  }
  Serial.println("Camera OK");

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("WiFi connecting");
  for (int i = 0; WiFi.status() != WL_CONNECTED && i < 40; i++) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nERROR: WiFi failed."); while(true) delay(1000);
  }
  Serial.printf("\nOpen http://%s in your browser\n", WiFi.localIP().toString().c_str());

  error_reporter = &micro_error_reporter;
  tensor_arena   = (uint8_t*)ps_malloc(kTensorArenaSize);
  if (!tensor_arena) {
    Serial.println("ERROR: ps_malloc failed! Enable OPI PSRAM."); while(true) delay(1000);
  }

  tfl_model = tflite::GetModel(g_person_detect_model_data);
  if (tfl_model->version() != TFLITE_SCHEMA_VERSION) {
    Serial.println("ERROR: Schema mismatch."); while(true) delay(1000);
  }

  resolver.AddAveragePool2D();
  resolver.AddConv2D();
  resolver.AddDepthwiseConv2D();
  resolver.AddReshape();
  resolver.AddSoftmax();
  resolver.AddFullyConnected();

  static tflite::MicroInterpreter interp(
      tfl_model, resolver, tensor_arena, kTensorArenaSize, error_reporter);
  interpreter = &interp;

  if (interpreter->AllocateTensors() != kTfLiteOk) {
    Serial.println("ERROR: AllocateTensors failed!"); while(true) delay(1000);
  }
  tfl_input = interpreter->input(0);
  Serial.printf("TFLite OK — arena used: %u bytes\n", interpreter->arena_used_bytes());

  results_mutex = xSemaphoreCreateMutex();

  // ── Stack increased to 32768 — required for jpg2rgb565 decode ────────────
  xTaskCreatePinnedToCore(inferenceTask, "infer", 32768, nullptr, 1, nullptr, 0);

  server.on("/",        handleRoot);
  server.on("/results", handleResults);
  server.on("/stream",  handleStream);
  server.begin();
  Serial.println("Server started — ready!\n");
}

void loop() {
  server.handleClient();
}