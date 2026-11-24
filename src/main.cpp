// RoboQuest bring-up test 3: camera preview + photo collection over Wi-Fi.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

const char* AP_NAME = "RoboQuest";
const char* AP_PASS = "treasure123";

WebServer server(80);
unsigned long framesOk = 0, framesFailed = 0;

bool cameraSetup() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_1;
  config.ledc_timer = LEDC_TIMER_1;
  config.pin_d0 = 4;   config.pin_d1 = 5;   config.pin_d2 = 18;  config.pin_d3 = 19;
  config.pin_d4 = 36;  config.pin_d5 = 39;  config.pin_d6 = 34;  config.pin_d7 = 35;
  config.pin_xclk = 21;
  config.pin_pclk = 22;
  config.pin_vsync = 25;
  config.pin_href = 23;
  config.pin_sccb_sda = 26;
  config.pin_sccb_scl = 27;
  config.pin_pwdn = -1;
  config.pin_reset = -1;
  config.xclk_freq_hz = 10000000;
  config.frame_size = FRAMESIZE_QVGA;         // 320 x 240
  config.pixel_format = PIXFORMAT_JPEG;       // the camera compresses each frame itself
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;  // capture only when asked
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  Serial.printf("Camera sensor ID: 0x%04X\n", s->id.PID);
  s->set_vflip(s, 1);    // orientation found by testing on this car
  s->set_hmirror(s, 0);
  delay(300);
  return true;
}

const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RoboQuest camera</title>
<style>body{font-family:sans-serif;text-align:center;background:#111;color:#eee}
img{width:640px;max-width:95%;image-rendering:pixelated;border:1px solid #555}
button{font-size:18px;margin:6px;padding:10px 16px}</style></head><body>
<h3>RoboQuest camera</h3>
<img id="v"><br>
<p id="st">connecting...</p>
<button onclick="flip('v')">Flip vertical</button>
<button onclick="flip('h')">Mirror horizontal</button>
<p id="o"></p>
<button onclick="save('x')">Save X</button>
<button onclick="save('decoy')">Save decoy</button>
<button onclick="save('background')">Save background</button>
<p id="n"></p>
<script>
const v=document.getElementById('v'),n=document.getElementById('n'),
      o=document.getElementById('o'),st=document.getElementById('st');
const count={x:0,decoy:0,background:0};
const orient={v:1,h:0};
let last=null,url=null,frames=0;
function show(){o.textContent='FLIP_VERTICAL = '+orient.v+'    MIRROR_HORIZONTAL = '+orient.h;}
async function flip(k){
  orient[k]=1-orient[k];
  try{await fetch('/orient?v='+orient.v+'&h='+orient.h);}catch(e){}
  show();
}
async function tick(){
  try{
    const r=await fetch('/capture?t='+Date.now());
    if(r.ok){
      last=await r.blob();
      if(url)URL.revokeObjectURL(url);
      url=URL.createObjectURL(last);
      v.src=url;
      frames++;
      st.textContent='live - frame '+frames;
    }else{
      st.textContent='camera error: HTTP '+r.status+' '+(await r.text());
    }
  }catch(e){
    st.textContent='no response from the car (check you are on the RoboQuest Wi-Fi)';
  }
  setTimeout(tick,200);
}
function save(label){
  if(!last)return;
  count[label]++;
  const a=document.createElement('a');
  a.href=URL.createObjectURL(last);
  a.download=label+'_'+String(count[label]).padStart(3,'0')+'.jpg';
  a.click();
  n.textContent='x: '+count.x+'   decoy: '+count.decoy+'   background: '+count.background;
}
show();tick();
</script></body></html>
)HTML";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleCapture() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    framesFailed++;
    Serial.printf("capture FAILED (ok so far: %lu, failed: %lu)\n", framesOk, framesFailed);
    server.send(503, "text/plain", "capture failed");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  framesOk++;
  if (framesOk % 50 == 0) Serial.printf("frames sent: %lu  failed: %lu\n", framesOk, framesFailed);
}

void handleOrient() {
  sensor_t* s = esp_camera_sensor_get();
  s->set_vflip(s, server.arg("v").toInt());
  s->set_hmirror(s, server.arg("h").toInt());
  server.send(200, "text/plain", "ok");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nRoboQuest bring-up test 3");

  // Why did the board start? 1 = power-on or RST button, 3 = software restart,
  // 4 = crash, 5/6/7 = watchdog (program froze), 9 = brownout (supply voltage dipped)
  Serial.printf("Reset reason code: %d\n", (int)esp_reset_reason());

  if (!cameraSetup()) {
    Serial.println("Stopping: camera not working.");
    while (true) delay(1000);
  }

  WiFi.softAP(AP_NAME, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // low transmit power: smaller current bursts
  Serial.printf("Wi-Fi network: %s  password: %s\n", AP_NAME, AP_PASS);
  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/capture", handleCapture);
  server.on("/orient", handleOrient);
  server.begin();
  Serial.printf("Free heap: %u  free PSRAM: %u\n", ESP.getFreeHeap(), ESP.getFreePsram());
}

void loop() {
  server.handleClient();
}