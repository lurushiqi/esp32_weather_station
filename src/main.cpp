#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_SGP30.h>
#include <SparkFunBME280.h>
#include <ESPmDNS.h>
#include <time.h>       // NTP 网络对时（顶栏显示日期/时间/星期）

// ===================== 一、配置区（可修改） =====================

const char    *WIFI_SSID     = "iQOO";
const char    *WIFI_PASSWORD = "llllffff";
// ⚠️ 脱敏：上面 SSID/密码为真实凭据，论文中只能写"连接校园/现场 WiFi"，绝不可出现。
const char    *MQTT_BROKER   = "broker.emqx.io";
const uint16_t MQTT_PORT     = 1883;
// ⚠️ 按传感器分主题发布（取代原先所有数据挤进 1 个主题）。主题刻意做得很短，方便课堂上学生快速订阅。
//   MQTT_TOPIC_BASE 是统一前缀，默认 "weather/"（weather＝天气/气象，含义直观）。多班同用公共 broker 时可改成 "c1/""c2/" 等班级代号；
//   想用裸主题（如直接 "temp_hum"）把下面改成 "" 即可。
//   4 个子主题（全局 String 在 setup() 里拼好）：
//     temp_hum   → "温度,湿度"
//     press_alt  → "气压,海拔"
//     air        → "CO2,TVOC,空气质量"
//     rain       → "雨量ADC,雨量等级"
const char    *MQTT_TOPIC_BASE = "weather/";

// NTP 对时（顶栏日期时间用）。国内用阿里云的授时服务器，速度最快最稳。
const char    *NTP_SERVER_1  = "ntp.aliyun.com";
const char    *NTP_SERVER_2  = "cn.pool.ntp.org";
const long     NTP_GMT_SHIFT = 8 * 3600;   // 东八区 UTC+8
const int      NTP_DST_SHIFT = 0;          // 中国不实行夏令时


#define DHT_PIN     25    // DHT11 温湿度（单总线）
#define RAIN_AO_PIN 34    // 雨滴传感器模拟量（ADC1_CH6，0~4095）
#define RAIN_DO_PIN 13    // 雨滴传感器数字量
#define DHT_TYPE    DHT11

// ---- 当地地理参数（！！！换地方必须改，否则气压会被误判成'偏低'） ----
// 原理：BME280 测到的是【本站气压】（你所在位置的实际大气压），
//       海拔越高气压越低，近地面约每升高 8.3 米气压下降 1 hPa。
//       气象台发布的海平面气压基准（约 1013 hPa）是【海平面气压】，两者不是一个东西。
//       本站气压 ≈ 海平面气压 − 海拔 ÷ 8.3
//
// LOCAL_ALTITUDE   ：当地海拔（米）。查法：① 用手机指南针/海拔 App 直接读
//                     ② 反推：海拔 ≈ (当地海平面气压 − 本站气压) × 8.3
//                     ③ 搜"XX市 海拔"或问地理老师
// REF_SEA_PRESSURE ：海平面气压基准（hPa）。此处按【国际标准大气 ISA】取
//                     1013.25 hPa 固定值 —— 教学场景最通用、最好解释，
//                     不随天气波动，任何一台设备读数一致，便于同学对照。
//                     若想让海拔读数更贴近当天实况，可改为当天在天气 App
//                     查到的真实海平面气压（通常 1000~1025 hPa）。
//
// 【本机设定地点】北京市 a 学校（论文化名，不暴露真实校名）· 海拔约 50 m
//   地处平原，海拔约 45~55 m，取 50 m。
//   标准大气下 50 m 对应本站气压 ≈ 1007 hPa。
#define LOCAL_ALTITUDE     50.0     // 北京市 a 学校，海拔约 50 m（论文化名）
#define REF_SEA_PRESSURE 1013.25    // 国际标准大气压（ISA 海平面），教学通用基准

#define READ_INTERVAL 5000   // 采样周期（毫秒）
#define HIST_LEN      120    // 历史点数：120 × 5 秒 ≈ 10 分钟

// ===================== 二、对象与全局状态 =====================

DHT            dht(DHT_PIN, DHT_TYPE);
BME280         bme;
Adafruit_SGP30 sgp;
WiFiClient     espClient;
PubSubClient   mqtt(espClient);
WebServer      server(80);

bool bme_ok = false;
bool sgp_ok = false;
bool dht_ok = false;

float    temperature = 0.0;
float    humidity    = 0.0;
uint16_t co2         = 400;
uint16_t tvoc        = 0;
float    pressure    = 0.0;
float    altitude    = 0.0;

int    rainAdc   = 0;
int    rainDo    = 0;
String rainLevel = "无雨";
String airQualityLevel = "传感器离线";

// 历史数据环形缓冲（曲线页与 CSV 导出使用）
float    histTemp[HIST_LEN];
float    histHum[HIST_LEN];
float    histCO2[HIST_LEN];
float    histTVOC[HIST_LEN];
float    histPress[HIST_LEN];
float    histAlt[HIST_LEN];
float    histRain[HIST_LEN];
uint32_t histTime[HIST_LEN];
uint32_t histEpoch[HIST_LEN];   // 各采样点的绝对时间戳（UTC 秒，由站端 NTP 授时），供 weather/history 下发
uint16_t histCount = 0;
uint8_t  histIdx   = 0;

bool     wifi_connected = false;
uint32_t last_read      = 0;
uint32_t upCount        = 0;    // MQTT 成功上报条数（每个子主题 +1）

// MQTT 分主题发布：统一前缀（MQTT_TOPIC_BASE）+ 子主题名
String  topicTempHum;     // 温湿度
String  topicPressAlt;    // 气压海拔
String  topicAir;         // 空气（CO₂ + TVOC + 空气质量）
String  topicRain;        // 雨量
String  topicHistory;     // 历史时序（retained，曲线页初始化用）
String  topicClock;       // 站端授时（retained，顶栏钟用）


// ===================== 三、函数声明 =====================
void   read_sensors();
void   push_history();
void   publish_data();
void   publish_history();   // 历史时序 → weather/history（retained）
void   publish_clock();     // 站端授时 → weather/clock（retained）
void   reconnect_mqtt();
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define WIFI_EVT_T arduino_event_id_t
#else
  #define WIFI_EVT_T WiFiEvent_t
#endif
void   WiFiEvent(WIFI_EVT_T event);
void   handleRoot();
void   handleHistory();
void   handleCSV();
String rainLevelFromAdc(int adc);
String airLevelFrom(uint16_t c, uint16_t tv);

// ===================== 四、初始化 =====================
void setup()
{
  Serial.begin(115200);
  Serial.println("\n===== 物联网气象站 · 检测端启动 =====");
  Serial.print("MAC 地址：");
  Serial.println(WiFi.macAddress());

  // 感知层初始化
  Wire.begin(21, 22);              // SDA=GPIO21, SCL=GPIO22
  pinMode(RAIN_DO_PIN, INPUT);
  dht.begin();

  // BME280：先试 0x76，再试 0x77
  bme.setI2CAddress(0x76);
  if (bme.begin()) {
    bme_ok = true;
    Serial.println("BME280 已连接 @0x76");
  } else {
    bme.setI2CAddress(0x77);
    if (bme.begin()) {
      bme_ok = true;
      Serial.println("BME280 已连接 @0x77");
    } else {
      Serial.println("未检测到 BME280，气压与海拔不可用");
    }
  }

  // 把海拔换算基准从库默认的 1013.25 hPa 改成当地实际海平面气压。
  // 不改的话，海平面气压每差 1 hPa，海拔就差约 8.3 米；
  // 天气变化能让海平面气压波动 ±30 hPa，对应海拔误差可达 ±250 米。
  if (bme_ok)
  {
    bme.setReferencePressure(REF_SEA_PRESSURE * 100.0);   // 注意：库里单位是 Pa
    Serial.printf("当地参数：海拔 %.0f m，海平面气压基准 %.0f hPa\n",
                  LOCAL_ALTITUDE, REF_SEA_PRESSURE);
    Serial.printf("据此推算本站气压正常范围约 %.0f ~ %.0f hPa\n",
                  REF_SEA_PRESSURE - LOCAL_ALTITUDE / 8.3 - 20.0,
                  REF_SEA_PRESSURE - LOCAL_ALTITUDE / 8.3 + 20.0);
  }

  // SGP30
  sgp_ok = sgp.begin();
  if (sgp_ok) {
    sgp.IAQinit();
    Serial.println("SGP30 已连接（首次使用需通电约 12 小时完成基线校准）");
  } else {
    Serial.println("未检测到 SGP30，CO₂ 与 TVOC 不可用");
  }

  // 网络层：WiFi
  WiFi.onEvent(WiFiEvent);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // 网络对时：顶栏要显示"日期 + 时分秒 + 星期"，必须先把系统时间对准。
  // 联网成功后由 NTP 服务器授时，之后由 ESP32 内部 RTC 自己走时。
  configTime(NTP_GMT_SHIFT, NTP_DST_SHIFT, NTP_SERVER_1, NTP_SERVER_2);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  // weather/history 历史 CSV 较长（约 120 行），必须放大发布缓冲，否则 PubSubClient 默认 256 字节会截断
  mqtt.setBufferSize(8192);

  // 拼出 6 个 MQTT 子主题（前缀统一从 MQTT_TOPIC_BASE 取，默认 "weather/"，方便学生订阅）
  topicTempHum  = String(MQTT_TOPIC_BASE) + "temp_hum";
  topicPressAlt = String(MQTT_TOPIC_BASE) + "press_alt";
  topicAir      = String(MQTT_TOPIC_BASE) + "air";
  topicRain     = String(MQTT_TOPIC_BASE) + "rain";
  topicHistory  = String(MQTT_TOPIC_BASE) + "history";   // retained：曲线页初始化（含开机前历史）
  topicClock    = String(MQTT_TOPIC_BASE) + "clock";      // retained：站端 NTP 授时，顶栏钟 / 曲线横轴
  Serial.printf("MQTT 主题前缀：%s（子主题：temp_hum / press_alt / air / rain / history / clock）\n", MQTT_TOPIC_BASE);

  // 应用层：网页服务
  server.on("/",        handleRoot);
  server.on("/history", handleHistory);
  server.on("/csv",     handleCSV);
  server.begin();
  Serial.println("网页服务已启动");
}

// ===================== 五、主循环 =====================
void loop()
{
  server.handleClient();
  reconnect_mqtt();
  if (mqtt.connected()) mqtt.loop();


  if (millis() - last_read >= READ_INTERVAL)
  {
    last_read = millis();
    read_sensors();
    push_history();
    publish_data();
  }
}

// ===================== 六、读取传感器 =====================
void read_sensors()
{
  // DHT11 温湿度
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (isnan(h) || isnan(t)) {
    dht_ok = false;
    humidity = 0; temperature = 0;
  } else {
    dht_ok = true;
    humidity = h; temperature = t;
  }

  // 雨滴传感器：水越多 → 导电越强 → 电压越低 → ADC 读数越小
  rainAdc = analogRead(RAIN_AO_PIN);
  rainDo  = digitalRead(RAIN_DO_PIN);
  // 注意：MH-RD 干燥时 AO 接近 4095，浸满水也只降到 600 左右。
  // 读到接近 0 基本是断线/没接好，必须挡掉，否则会误报"大雨"。
  if      (rainAdc < 30)   rainLevel = "无雨";   // 断线保护：按无雨处理
  else if (rainAdc > 3500) rainLevel = "无雨";
  else if (rainAdc > 2500) rainLevel = "小雨";
  else if (rainAdc > 1500) rainLevel = "中雨";
  else                     rainLevel = "大雨";

  // SGP30 气体传感器
  if (sgp_ok)
  {
    sgp.IAQmeasure();
    co2  = sgp.eCO2;
    tvoc = sgp.TVOC;
    if      (co2 <= 600  && tvoc <= 50)  airQualityLevel = "优";
    else if (co2 <= 1000 && tvoc <= 100) airQualityLevel = "良";
    else if (co2 <= 1500 && tvoc <= 200) airQualityLevel = "中";
    else                                 airQualityLevel = "差";
  }

  // BME280：原始单位为 Pa，除以 100 得到 hPa
  if (bme_ok)
  {
    pressure = bme.readFloatPressure() / 100.0;
    altitude = bme.readFloatAltitudeMeters();
  }

  Serial.printf("%.1f℃ %.1f%% CO2=%d TVOC=%d %.1fhPa %.1fm 雨量ADC=%d DO=%d (%s) 空气%s\n",
                temperature, humidity, co2, tvoc, pressure, altitude,
                rainAdc, rainDo, rainLevel.c_str(), airQualityLevel.c_str());
}


// ===================== 七、MQTT 上报（按传感器分 4 个主题） =====================
void publish_data()
{
  if (!(mqtt.connected() && wifi_connected)) return;

  char buf[64];

  // ① 温湿度：温度,湿度
  snprintf(buf, sizeof(buf), "%.2f,%.2f", temperature, humidity);
  if (mqtt.publish(topicTempHum.c_str(), buf))  upCount++;

  // ② 气压、海拔：气压,海拔
  snprintf(buf, sizeof(buf), "%.1f,%.1f", pressure, altitude);
  if (mqtt.publish(topicPressAlt.c_str(), buf)) upCount++;

  // ③ 空气：CO₂,TVOC,空气质量（三者都来自 SGP30，放一起）
  snprintf(buf, sizeof(buf), "%d,%d,%s", co2, tvoc, airQualityLevel.c_str());
  if (mqtt.publish(topicAir.c_str(), buf))      upCount++;

  // ④ 雨量：雨量ADC,雨量等级
  snprintf(buf, sizeof(buf), "%d,%s", rainAdc, rainLevel.c_str());
  if (mqtt.publish(topicRain.c_str(), buf))     upCount++;

  // ⑤ 站端授时：epoch秒,日期,时间,星期（retained，顶栏钟 / 曲线横轴用）
  publish_clock();

  // ⑥ 历史时序：每 15 秒下发一次 retained 快照（含开机前 10 分钟数据）
  static uint32_t lastHistPub = 0;
  if (millis() - lastHistPub >= 15000) { publish_history(); lastHistPub = millis(); }
}

// ⑦ 站端授时主题（weather/clock）：retained，浏览器订阅后立即拿到站端 NTP 北京时间
void publish_clock()
{
  if (!(mqtt.connected() && wifi_connected)) return;
  struct tm ti;
  if (!getLocalTime(&ti, 0)) return;
  static const char *WK[7] = {"星期日","星期一","星期二","星期三","星期四","星期五","星期六"};
  char buf[64];
  snprintf(buf, sizeof(buf), "%lu,%04d-%02d-%02d,%02d:%02d:%02d,%s",
           (unsigned long)time(NULL),
           ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
           ti.tm_hour, ti.tm_min, ti.tm_sec, WK[ti.tm_wday]);
  mqtt.publish(topicClock.c_str(), buf, true);  // retained
}

// ⑧ 历史时序主题（weather/history）：retained，CSV 格式，曲线页初始化（含开机前数据）
// 首行为表头：ep,temp,hum,co2,tvoc,press,alt,rain；其后每行 = 绝对时间戳(UTC秒),各变量
void publish_history()
{
  if (!(mqtt.connected() && wifi_connected)) return;
  String s = "ep,temp,hum,co2,tvoc,press,alt,rain\n";
  for (uint16_t i = 0; i < histCount; i++)
  {
    uint8_t k = (uint8_t)((histCount < HIST_LEN) ? i : (histIdx + i) % HIST_LEN);
    char row[96];
    snprintf(row, sizeof(row), "%lu,%.1f,%.1f,%d,%d,%.1f,%.1f,%.0f\n",
             (unsigned long)histEpoch[k], histTemp[k], histHum[k],
             (int)histCO2[k], (int)histTVOC[k], histPress[k], histAlt[k], histRain[k]);
    s += row;
  }
  mqtt.publish(topicHistory.c_str(), (const uint8_t*)s.c_str(), s.length(), true);  // retained
}

// ===================== 八、历史缓存 =====================
void push_history()
{
  histTemp[histIdx]  = temperature;
  histHum[histIdx]   = humidity;
  histCO2[histIdx]   = (float)co2;
  histTVOC[histIdx]  = (float)tvoc;
  histPress[histIdx] = pressure;
  histAlt[histIdx]   = altitude;
  histRain[histIdx]  = (float)rainAdc;
  histTime[histIdx]  = millis() / 1000;
  histEpoch[histIdx] = (uint32_t)time(NULL);   // 绝对时间戳（NTP 授时），供 weather/history 下发
  histIdx = (histIdx + 1) % HIST_LEN;
  if (histCount < HIST_LEN) histCount++;
}

// ===================== 九、网页看板主页 =====================
//   - 顶部建议句与表情随实测数据动态变化
// 布局：动态建议条 → 4 张主卡 → 3 张次卡 → 页脚
// ==============================================================
void handleRoot()
{
  // 本站气压的正常范围 = 当地海平面气压 − 海拔压降，再留 ±20 hPa 给天气波动
  float pressMid = REF_SEA_PRESSURE - LOCAL_ALTITUDE / 8.3;
  float pressLo  = pressMid - 20.0;
  float pressHi  = pressMid + 20.0;

  String html = "";
  html.reserve(13000);

  html += "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>校园气象监测站</title>";
  html += "<link rel='icon' href='data:image/svg+xml,<svg xmlns=%22http://www.w3.org/2000/svg%22 viewBox=%220 0 100 100%22><text y=%22.9em%22 font-size=%2290%22>&#127780;</text></svg>'>";
  html += "<style>";
  html += "*{margin:0;padding:0;box-sizing:border-box;font-family:'Microsoft YaHei',sans-serif;}";
  html += "html,body{height:100%;}";
  // 竖向撑满整屏：body 高度锁死 100vh，用 grid 五行(页头/建议/主卡/次卡/页脚)分配空间。
  // 行高用 minmax(min-content,1fr)：大屏上仍均分撑满；窗口偏矮时行不会被压塌裁字，改为出现滚动条。
  html += "body{background:#eef4fb;color:#2c3440;padding:12px 14px;height:100vh;display:grid;";
  html += "grid-template-rows:auto auto minmax(min-content,1fr) minmax(min-content,1fr) auto;gap:12px;overflow:auto;}";
  html += ".hdrOuter{position:relative;}";
  html += ".adv{margin:0;}";
  html += ".main{margin:0;}";
  html += ".minor{margin:0;}";
  html += ".ft{margin:0;}";


  // ---------- 页头：时间条 + 运行状态 ----------
  html += ".hdr{display:flex;align-items:center;gap:14px;flex-wrap:wrap;}";
  html += ".hdr .lg{font-size:40px;line-height:1;}";
  html += ".hdr h1{font-size:34px;font-weight:bold;color:#1b2735;letter-spacing:1px;}";
  html += ".hdr .rt{margin-left:auto;font-size:17px;color:#8a94a6;}";
  html += ".hdr .rt b{color:#2d8aff;font-size:19px;}";
  // 顶栏中间的日期 / 时间 / 星期（绝对居中，不受左右内容影响）
  html += ".clk{position:absolute;left:0;right:0;top:0;height:100%;display:flex;align-items:center;justify-content:center;gap:16px;pointer-events:none;}";
  html += ".clk .dt{font-size:24px;font-weight:bold;color:#1b2735;letter-spacing:1px;}";
  html += ".clk .tm{font-size:30px;font-weight:bold;color:#2d8aff;letter-spacing:2px;font-variant-numeric:tabular-nums;}";
  html += ".clk .wk{font-size:24px;font-weight:bold;color:#1b2735;letter-spacing:1px;}";
  html += ".hdrOuter{position:relative;}";

  // ---------- 顶部动态建议条（整行居中） ----------
  html += ".adv{color:#fff;border-radius:18px;padding:14px 26px;display:flex;align-items:center;justify-content:center;gap:18px;text-align:center;}";
  html += ".adv .em{font-size:52px;line-height:1;}";
  html += ".adv .tx{font-size:28px;font-weight:bold;line-height:1.4;}";
  html += ".adv .seg{font-size:20px;opacity:.95;margin-top:5px;}";
  html += ".adv-g{background:linear-gradient(120deg,#38d17a,#00a849);}";
  html += ".adv-o{background:linear-gradient(120deg,#ffb74d,#f57c00);}";
  html += ".adv-r{background:linear-gradient(120deg,#ff8a80,#e53935);}";


  // ---------- 主卡：温度、湿度、CO₂、雨量 ----------
  html += ".main{display:grid;grid-template-columns:repeat(4,1fr);gap:14px;min-height:0;height:100%;}";
  // 标签小字顶部 → 数值独占一行（与单位同字号、卡片内居中）→ 状态胶囊+合适区间 → 底部分级明细
  html += ".big{border-radius:18px;padding:16px 24px 13px;color:#fff;cursor:pointer;box-shadow:0 4px 16px rgba(45,138,255,.10);display:flex;flex-direction:column;justify-content:space-between;overflow:hidden;}";
  html += ".big .hd{display:flex;align-items:center;flex:0 0 auto;}";
  html += ".big .nm{font-size:56px;font-weight:bold;opacity:.95;letter-spacing:3px;line-height:1;}";
  html += ".big .em{font-size:52px;margin-left:auto;line-height:1;}";
  html += ".big .vv{font-size:104px;font-weight:bold;line-height:1;letter-spacing:-3px;flex:0 0 auto;text-align:center;}";
  html += ".big .uu{font-size:104px;font-weight:normal;opacity:.9;margin-left:4px;letter-spacing:-2px;}";
  html += ".big .row3{display:flex;align-items:center;gap:14px;flex-wrap:wrap;flex:0 0 auto;}";
  html += ".big .tg{display:inline-block;background:rgba(255,255,255,.28);padding:4px 24px;border-radius:26px;font-size:27px;font-weight:bold;}";
  html += ".big .rng{font-size:25px;opacity:.97;font-weight:bold;}";
  html += ".big .foot{padding-top:9px;border-top:1px solid rgba(255,255,255,.35);font-size:20px;opacity:.92;flex:0 0 auto;}";
  html += ".big .foot .ao{margin-bottom:4px;opacity:.95;}.big .foot .ao2{margin-bottom:8px;opacity:.85;}";
  html += ".big .chips{display:flex;gap:8px;flex-wrap:wrap;}";
  html += ".big .chips .ck{background:rgba(255,255,255,.22);border-radius:10px;padding:4px 12px;font-size:17px;white-space:nowrap;}";
  html += ".rng-s{font-size:18px;line-height:1.5;}";
  html += ".bg-green{background:linear-gradient(135deg,#38d17a,#00a849);}";
  html += ".bg-blue{background:linear-gradient(135deg,#5aa9ff,#1a75e0);}";
  html += ".bg-orange{background:linear-gradient(135deg,#ffb74d,#f57c00);}";
  html += ".bg-red{background:linear-gradient(135deg,#ff8a80,#e53935);}";
  html += ".bg-gray{background:linear-gradient(135deg,#b0bec5,#78909c);}";

  // ---------- 次卡：TVOC、气压、海拔（淡色底 + 顶部色条，配色与 TFT 屏一致） ----------
  html += ".minor{display:grid;grid-template-columns:repeat(3,1fr);gap:14px;min-height:0;height:100%;}";
  html += ".sm{border-radius:17px;padding:14px 24px 11px;cursor:pointer;display:flex;flex-direction:column;justify-content:space-between;overflow:hidden;";
  html += "border-top:5px solid #c8d4e4;box-shadow:0 3px 14px rgba(45,138,255,.08);";
  html += "transition:transform .12s,box-shadow .12s;}";
  html += "#cTVOC{background:#fff7ed;border-top-color:#FF9800;}#cPress{background:#f1f5f9;border-top-color:#90a4ae;}#cAlt{background:#f5f3ff;border-top-color:#8b5cf6;}";
  html += ".sm:hover{transform:translateY(-2px);box-shadow:0 6px 20px rgba(45,138,255,.16);}";
  html += ".sm .hd{display:flex;align-items:center;flex:0 0 auto;}";
  html += ".sm .nm{font-size:48px;font-weight:bold;color:#3d4a5c;letter-spacing:2px;line-height:1;}";
  html += ".sm .ic{font-size:48px;line-height:1;margin-left:auto;}";
  html += ".sm .vv{font-size:88px;font-weight:bold;color:#2c3440;line-height:1;letter-spacing:-2px;flex:0 0 auto;text-align:center;}";
  html += ".sm .uu{font-size:88px;font-weight:normal;color:#5a6675;margin-left:4px;letter-spacing:-1px;}";
  html += ".sm .row3{display:flex;align-items:center;gap:12px;flex-wrap:wrap;flex:0 0 auto;}";
  html += ".tg2{display:inline-block;padding:4px 22px;border-radius:24px;font-size:25px;font-weight:bold;color:#fff;}";
  html += ".tg-g2{background:#00C853;}.tg-n2{background:#90a4ae;}";
  html += ".sm .rng{font-size:22px;color:#4a5568;font-weight:bold;}";
  html += ".sm .rng b{color:#1a9e54;}";
  html += ".sm .foot{padding-top:8px;border-top:1px solid rgba(120,140,165,.25);font-size:19px;color:#7a8698;flex:0 0 auto;}";
  html += ".tg{font-size:26px;font-weight:bold;color:#fff;padding:6px 24px;border-radius:24px;}";
  html += ".tg-g{background:#00C853;}.tg-b{background:#2196F3;}.tg-o{background:#FF9800;}";
  html += ".tg-r{background:#F44336;}.tg-n{background:#90a4ae;}";
  html += ".sl-green{border-top-color:#00C853;}.sl-blue{border-top-color:#2196F3;}";
  html += ".sl-orange{border-top-color:#FF9800;}.sl-red{border-top-color:#F44336;}.sl-gray{border-top-color:#c8d4e4;}";

  // ---------- 页脚 ----------
  html += ".ft{background:#fff;border-radius:14px;padding:11px 20px;display:flex;";
  html += "justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px;";
  html += "box-shadow:0 2px 10px rgba(45,138,255,.06);font-size:18px;color:#5a6675;}";
  html += ".ft .lf{display:flex;align-items:center;gap:16px;flex-wrap:wrap;}";
  html += ".ft b{color:#2c3440;}";
  html += ".ft .sp{color:#d5dce6;}";
  html += ".dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:7px;vertical-align:middle;}";
  html += ".d-on{background:#00C853;box-shadow:0 0 0 3px rgba(0,200,83,.18);}";
  html += ".d-off{background:#e53935;box-shadow:0 0 0 3px rgba(229,57,53,.18);}";
  html += ".ft .hint{color:#a3adbb;}";
  html += ".ft a{color:#2d8aff;text-decoration:none;font-weight:bold;margin-left:16px;font-size:18px;}";

  // ---------- 数值刷新反馈 ----------
  html += "@keyframes pop{0%{transform:scale(1)}45%{transform:scale(1.04)}100%{transform:scale(1)}}";
  html += ".pulse{animation:pop .5s ease;}";
  html += "@media(min-width:1800px){.adv .tx{font-size:46px;} .adv .em{font-size:68px;} .adv .seg{font-size:22px;} .big .vv{font-size:112px;} .sm .vv{font-size:94px;} .big .uu{font-size:112px;} .sm .uu{font-size:94px;} .big .nm{font-size:60px;} .sm .nm{font-size:52px;} .big .em{font-size:56px;} .sm .ic{font-size:52px;} .big .rng{font-size:27px;} .sm .rng{font-size:24px;} .big .foot{font-size:22px;} .sm .foot{font-size:21px;} .big .tg{font-size:28px;} .tg{font-size:26px;}}";
  html += "@media(max-width:1700px){.big .vv{font-size:72px;} .sm .vv{font-size:62px;} .big .uu{font-size:72px;} .sm .uu{font-size:62px;} .big .nm{font-size:36px;} .sm .nm{font-size:32px;} .big .em{font-size:40px;} .sm .ic{font-size:38px;} .big .rng{font-size:19px;} .sm .rng{font-size:18px;} .rng-s{font-size:15px;} .big .foot{font-size:16px;} .sm .foot{font-size:16px;} .big .tg{font-size:20px;padding:4px 16px;} .tg{font-size:18px;padding:4px 15px;} .big .row3{margin-top:12px;} .sm .row3{margin-top:10px;}}";
  // ---------- 矮窗口（如笔记本未全屏）：整体缩小卡片字号，底部明细仍完整可见；建议条高度不变 ----------
  html += "@media(max-height:920px){.big .vv{font-size:76px;} .big .uu{font-size:76px;} .big .nm{font-size:40px;} .big .em{font-size:40px;} .big{padding:12px 20px 10px;} .big .tg{font-size:21px;padding:4px 18px;} .tg{font-size:21px;padding:4px 16px;} .big .rng{font-size:20px;} .rng-s{font-size:16px;} .big .foot{font-size:17px;padding-top:7px;} .big .foot .ao2{margin-bottom:6px;} .sm .vv{font-size:64px;} .sm .uu{font-size:64px;} .sm .nm{font-size:36px;} .sm .ic{font-size:36px;} .sm{padding:11px 20px 9px;} .sm .rng{font-size:18px;} .sm .foot{font-size:16px;padding-top:6px;} .clk .dt{font-size:20px;} .clk .tm{font-size:25px;} .clk .wk{font-size:20px;} .hdr h1{font-size:28px;} .hdr .lg{font-size:34px;}}";
  // ---------- 平板 / 手机竖屏（≤1000px）----------
  html += "@media(max-width:1000px){";
  html += "body{height:auto;min-height:100vh;overflow:auto;display:block;}";
  html += ".hdrOuter{position:static;}";
  html += ".clk{position:static;height:auto;justify-content:center;gap:12px;margin-top:8px;}";
  html += ".clk .dt{font-size:18px;} .clk .tm{font-size:22px;} .clk .wk{font-size:18px;}";
  html += ".hdr h1{font-size:26px;} .hdr .lg{font-size:32px;}";
  html += ".main{grid-template-columns:repeat(2,1fr);height:auto;margin-top:12px;}";
  html += ".minor{grid-template-columns:repeat(2,1fr);height:auto;margin-top:12px;}";
  html += ".big,.sm{min-height:170px;}";
  html += ".adv{margin-top:12px;min-height:0;padding:12px 18px;}";
  html += ".adv .em{font-size:40px;} .adv .tx{font-size:24px;} .adv .seg{font-size:16px;}";
  html += ".big .vv{font-size:60px;} .sm .vv{font-size:52px;}";
  html += ".big .uu{font-size:60px;} .sm .uu{font-size:52px;}";
  html += ".big .nm{font-size:22px;} .sm .nm{font-size:20px;}";
  html += ".big .em{font-size:32px;} .sm .ic{font-size:32px;}";
  html += ".big .rng{font-size:15px;} .sm .rng{font-size:14px;} .rng-s{font-size:13px;}";
  html += ".big .tg{font-size:16px;padding:3px 13px;} .tg{font-size:15px;padding:3px 12px;}";
  html += ".big .foot{font-size:14px;} .sm .foot{font-size:14px;}";
  html += ".ft{margin-top:12px;font-size:14px;}";
  html += "}";

  // ---------- 手机（≤620px）：单列 ----------
  html += "@media(max-width:620px){";
  html += "body{padding:10px;}";
  html += ".main{grid-template-columns:1fr;} .minor{grid-template-columns:1fr;}";
  html += ".big,.sm{min-height:150px;padding:14px 16px;}";
  html += ".hdr .lg{font-size:28px;} .hdr h1{font-size:22px;} .hdr .rt{font-size:13px;}";
  html += ".clk{gap:9px;margin-top:6px;} .clk .dt{font-size:15px;} .clk .tm{font-size:19px;} .clk .wk{font-size:15px;}";
  html += ".adv{flex-direction:column;gap:8px;padding:14px 16px;}";
  html += ".adv .em{font-size:36px;} .adv .tx{font-size:20px;} .adv .seg{font-size:14px;}";
  html += ".big .vv{font-size:56px;} .sm .vv{font-size:48px;}";
  html += ".big .uu{font-size:56px;} .sm .uu{font-size:48px;}";
  html += ".big .nm{font-size:20px;} .sm .nm{font-size:18px;}";
  html += ".big .rng{font-size:13px;} .sm .rng{font-size:12.5px;} .big .foot,.sm .foot{font-size:12px;}";
  html += ".ft{font-size:12.5px;padding:10px 14px;gap:8px;}";
  html += ".ft .lf{gap:10px;} .ft .hint{display:none;}";
  html += "}";

  // ---------- 曲线弹窗（替代原 /chart 跳转，纯 MQTT：历史来自 weather/history，实时来自直播流） ----------
  html += "#modal{position:fixed;inset:0;z-index:50;display:none;}";
  html += "#modal.show{display:block;}";
  html += ".m-mask{position:absolute;inset:0;background:rgba(20,32,46,.55);backdrop-filter:blur(2px);}";
  html += ".m-box{position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);width:min(960px,94vw);max-height:92vh;overflow:auto;background:#fff;border-radius:22px;padding:18px 20px 16px;box-shadow:0 18px 60px rgba(0,0,0,.3);}";
  html += ".m-top{display:flex;align-items:center;gap:12px;margin-bottom:10px;flex-wrap:wrap;}";
  html += ".m-title{font-size:24px;font-weight:bold;color:#2d8aff;}";
  html += ".m-csv{padding:8px 16px;border-radius:12px;background:#00C853;color:#fff;text-decoration:none;font-size:14px;font-weight:bold;}";
  html += ".m-close{margin-left:auto;width:38px;height:38px;border-radius:50%;background:#eef2f8;color:#5b6573;font-size:20px;line-height:38px;text-align:center;cursor:pointer;}";
  html += ".m-canvas{position:relative;width:100%;height:58vh;min-height:300px;}";
  html += ".m-canvas canvas{width:100%;height:100%;display:block;cursor:crosshair;}";
  html += ".m-cur{margin-top:12px;text-align:center;font-size:17px;color:#555;}";
  html += ".m-cur b{font-size:32px;vertical-align:middle;margin:0 6px;color:var(--mc,#2d8aff);}";
  html += ".m-stat{margin-top:8px;text-align:center;font-size:15px;color:#6b7688;}";
  html += ".m-stat b{color:#2c3440;font-size:19px;margin:0 3px;}";
  html += ".m-tip{margin-top:10px;text-align:center;font-size:12.5px;color:#8a94a6;}";

  html += "</style></head><body>";

  // ---------- 页头（时间条绝对居中，标题在左、状态在右） ----------
  html += "<div class='hdrOuter'><div class='hdr'>";
  html += "<div class='lg'>🌤️</div>";
  html += "<div><h1>校园气象监测站</h1></div>";
  html += "<div class='rt'>已连接 <b id='fUp'>--</b>　已接收 <b id='nUp'>0</b> 条</div>";
  html += "</div>";
  html += "<div class='clk'><span class='dt' id='cDate'>----/--/--</span>";
  html += "<span class='tm' id='cTime'>--:--:--</span>";
  html += "<span class='wk' id='cWeek'>星期-</span></div></div>";

  // ---------- 动态建议条（整行居中：表情 + 主句，副句另起一行居中） ----------
  html += "<div class='adv adv-g' id='advBar'>";
  html += "<div class='em' id='aEm'>😊</div>";
  html += "<div><div class='tx' id='aTx'>正在获取数据…</div>";
  html += "<div class='seg' id='aSeg'>--</div></div></div>";


  // ---------- 主卡（标签置顶小字 → 数值独占一行居中 → 状态胶囊＋合适区间 → 底部分级明细） ----------
  html += "<div class='main'>";
  html += "<div class='big bg-gray' id='cTemp' onclick='go(\"temp\")'>";
  html += "<div class='hd'><span class='nm'>温度</span><span class='em' id='eTemp'>🌡</span></div>";
  html += "<div class='vv'><span id='vTemp'>--</span><span class='uu'>℃</span></div>";
  html += "<div class='row3'><span class='tg' id='tTemp'>--</span>";
  html += "<span class='rng'><b>✓ 舒适区间 18–26℃</b></span></div>";
  html += "<div class='foot'>偏冷 &lt;18　偏热 &gt;26</div></div>";

  html += "<div class='big bg-gray' id='cHum' onclick='go(\"hum\")'>";
  html += "<div class='hd'><span class='nm'>湿度</span><span class='em' id='eHum'>💧</span></div>";
  html += "<div class='vv'><span id='vHum'>--</span><span class='uu'>%</span></div>";
  html += "<div class='row3'><span class='tg' id='tHum'>--</span>";
  html += "<span class='rng'><b>✓ 舒适区间 40–65%</b></span></div>";
  html += "<div class='foot'>干燥 &lt;40　潮湿 &gt;65</div></div>";

  html += "<div class='big bg-gray' id='cCO2' onclick='go(\"co2\")'>";
  html += "<div class='hd'><span class='nm'>CO₂</span><span class='em' id='eCO2'>💨</span></div>";
  html += "<div class='vv'><span id='vCO2'>--</span><span class='uu'>ppm</span></div>";
  html += "<div class='row3'><span class='tg' id='tCO2'>--</span>";
  html += "<span class='rng rng-s'><b>✓ 健康区间 ≤1000ppm（优·良）</b></span></div>";
  html += "<div class='foot'>偏高 1000–1500　过高 &gt;1500</div></div>";

  html += "<div class='big bg-gray' id='cRain' onclick='go(\"rain\")'>";
  html += "<div class='hd'><span class='nm'>雨量</span><span class='em' id='eRain'>☀️</span></div>";
  html += "<div class='vv'><span id='vRain'>--</span></div>";
  html += "<div class='foot'>";
  html += "<div class='ao'>AO 当前读数 <span id='vRainAdc'>--</span></div>";
  html += "<div class='ao2'>数值越小雨越大，<30 视为断线</div>";
  html += "</div></div></div>";
  html += "</div>";

  // ---------- 次卡（标签置顶小字 → 数值独占一行居中 → 状态胶囊＋合适区间 → 底部分级明细） ----------
  html += "<div class='minor'>";
  html += "<div class='sm sl-gray' id='cTVOC' onclick='go(\"tvoc\")'>";
  html += "<div class='hd'><span class='nm'>TVOC</span><span class='ic'>🧪</span></div>";
  html += "<div class='vv'><span id='vTVOC'>--</span><span class='uu'>ppb</span></div>";
  html += "<div class='row3'><span class='tg tg-n' id='tTVOC'>--</span>";
  html += "<span class='rng'><b>✓ 健康区间 ≤100ppb（清新·正常）</b></span></div>";
  html += "<div class='foot'>偏高 100–200　过高 &gt;200</div></div>";

  html += "<div class='sm sl-gray' id='cPress' onclick='go(\"press\")'>";
  html += "<div class='hd'><span class='nm'>气压</span><span class='ic'>🌪️</span></div>";
  html += "<div class='vv'><span id='vPress'>--</span><span class='uu'>hPa</span></div>";
  html += "<div class='row3'><span class='tg tg-n' id='tPress'>--</span>";
  html += "<span class='rng'><b>✓ 正常 " + String(pressLo, 0) + "–" + String(pressHi, 0) + " hPa</b></span></div>";
  html += "<div class='foot'>&lt; 偏低　&gt; 偏高（海拔 " + String(LOCAL_ALTITUDE, 0) + " m 折算）</div></div>";

  html += "<div class='sm sl-gray' id='cAlt' onclick='go(\"alt\")'>";
  html += "<div class='hd'><span class='nm'>海拔</span><span class='ic'>⛰️</span></div>";
  html += "<div class='vv'><span id='vAlt'>--</span><span class='uu'>m</span></div>";
  html += "<div class='row3'><span class='tg tg-n' id='tAlt'>--</span>";
  html += "<span class='rng'><b>✓ 由本站气压标准换算</b></span></div>";
  html += "<div class='foot' id='rAlt'>换算值随本站气压与天气波动</div></div>";
  html += "</div>";

  // ---------- 页脚：IP / 域名 / 连接状态（实时） ----------
  html += "<div class='ft'><div class='lf'>";
  html += "<span>IP：<b>" + WiFi.localIP().toString() + "</b></span>";
  html += "<span>域名：<b>esp32station.local</b></span>";
  html += "<span class='sp'>|</span>";
  html += "<span><i class='dot d-off' id='dW'></i>数据：<b id='sW'>检测中</b></span>";
  html += "<span class='sp'>|</span>";
  html += "<span><i class='dot d-off' id='dM'></i>MQTT：<b id='sM'>检测中</b></span>";
  html += "<span class='hint'>点击卡片查看该变量的变化曲线</span>";
  html += "</div><div><a href='/csv'>导出 CSV</a></div></div>";

  // ---------- 曲线弹窗（纯 MQTT：历史来自 weather/history，实时来自直播流；不再依赖同网访问 /chart） ----------
  html += "<div id='modal'><div class='m-mask' onclick='closeChart()'></div><div class='m-box'>";
  html += "<div class='m-top'><span class='m-title' id='mTitle'>实时曲线</span>";
  html += "<a class='m-csv' href='#' onclick='exportChartCSV();return false;'>导出 CSV</a>";
  html += "<span class='m-close' onclick='closeChart()'>✕</span></div>";
  html += "<div class='m-canvas'><canvas id='mCv'></canvas></div>";
  html += "<div class='m-cur'>当前 <b id='mCur'>--</b><span id='mUnit'></span></div>";
  html += "<div class='m-stat'>最近 <b id='mN'>0</b> 个点　最低 <b id='mMin'>--</b>　最高 <b id='mMax'>--</b>　平均 <b id='mAvg'>--</b></div>";
  html += "<div class='m-tip'>曲线数字为实测值；鼠标移到曲线上可看任意点数值与时间；历史来自气象站发布的 weather/history（含开机前数据），实时值来自 MQTT 直播流</div>";
  html += "</div></div>";

  // ---------- 脚本 ----------
  html += "<script src='https://unpkg.com/mqtt/dist/mqtt.min.js'></script>";
  html += "<script>";
  html += "function S(id,v){const e=document.getElementById(id);if(e)e.innerText=v;}";
  html += "function SH(id,v){const e=document.getElementById(id);if(e)e.innerHTML=v;}";
  html += "function C(id,c){const e=document.getElementById(id);if(e)e.className=c;}";
  html += "function pulse(id){const e=document.getElementById(id);if(!e)return;e.classList.add('pulse');setTimeout(function(){e.classList.remove('pulse');},520);}";
  html += "let P={};";

  // ===== 纯 MQTT 网页：浏览器经 MQTT over WebSocket 订阅 检测端 发布的主题（与显示端同一总线） =====
  html += "const BROKER='wss://broker.emqx.io:8084/mqtt';";
  html += "const LOCAL_ALT=" + String(LOCAL_ALTITUDE, 0) + ";";   // 海拔基准，弹窗纵轴用
  html += "let D={sen:{dht:0,bme:0,sgp:0},temp:undefined,hum:undefined,co2:undefined,tvoc:undefined,press:undefined,alt:undefined,rainAdc:undefined,rain:'--',air:'优'};";
  html += "let cli=null,brokerOn=false,lastMsg=0,msgCnt=0,pageStart=Date.now();";
  html += "let HIST=null;";                          // 解析后的 weather/history
  html += "let clockEp=0,clockRecv=0;";              // 站端 epoch 秒 + 本地收到时刻（用于平滑秒针）
  html += "let chartSel=null,chartData=[],chartDec=1;";  // 弹窗曲线状态
  html += "function num(x){const v=parseFloat(x);return isNaN(v)?undefined:v;}";
  html += "function onMsg(topic,pl){const p=(pl&&pl.toString)?pl.toString():String(pl);const a=p.split(',');lastMsg=Date.now();msgCnt++;S('nUp',msgCnt);";
  // 历史主题（retained）：解析后若弹窗开着则立即重绘
  html += " if(topic.endsWith('/history')||topic==='weather/history'){parseHist(p);if(chartSel)chartSeed();return;}";
  // 授时主题（retained）：站端 NTP 北京时间，覆盖浏览器本地钟
  html += " if(topic.endsWith('/clock')||topic==='weather/clock'){clockEp=+a[0]||0;clockRecv=Date.now();setClock(a[1],a[2],a[3]);return;}";
  html += " let lv=[];";
  html += " if(topic.endsWith('temp_hum')){D.temp=num(a[0]);D.hum=num(a[1]);D.sen.dht=(D.temp!==undefined&&D.hum!==undefined)?1:0;lv=[['temp',D.temp],['hum',D.hum]];}";
  html += " else if(topic.endsWith('press_alt')){D.press=num(a[0]);D.alt=num(a[1]);D.sen.bme=(D.press!==undefined&&D.alt!==undefined)?1:0;lv=[['press',D.press],['alt',D.alt]];}";
  html += " else if(topic.endsWith('air')){D.co2=num(a[0]);D.tvoc=num(a[1]);D.air=a[2]||'优';D.sen.sgp=(D.co2!==undefined)?1:0;lv=[['co2',D.co2],['tvoc',D.tvoc]];}";
  html += " else if(topic.endsWith('rain')){D.rainAdc=num(a[0]);D.rain=a[1]||'--';lv=[['rain',D.rainAdc]];}";
  html += " else{render();return;}";
  // 若弹窗正显示本主题里的某个变量，把实时点追加进曲线
  html += " if(chartSel){for(let i=0;i<lv.length;i++){if(lv[i][0]===chartSel&&lv[i][1]!==undefined)chartPush(clockEp,lv[i][1]);}}";
  html += " render();}";
  // 顶栏钟：优先用站端 NTP（weather/clock），未收到前用浏览器本地钟兜底
  html += "function setClock(dt,tm,wk){S('cDate',dt);S('cTime',tm);S('cWeek',wk);}";
  html += "function clockNow(){const n=new Date();const W=['日','一','二','三','四','五','六'];const p=function(x){return String(x).padStart(2,'0');};";
  html += " S('cDate',n.getFullYear()+'-'+p(n.getMonth()+1)+'-'+p(n.getDate()));";
  html += " S('cTime',p(n.getHours())+':'+p(n.getMinutes())+':'+p(n.getSeconds()));";
  html += " S('cWeek','星期'+W[n.getDay()]);}";
  // 每秒走字：以站端 epoch 为基准推算，秒针平滑；无站端时间时回退浏览器钟
  html += "function clockTick(){if(clockEp>0){const st=clockEp+(Date.now()-clockRecv)/1000;const d=new Date(st*1000);const p=function(x){return String(x).padStart(2,'0');};S('cTime',p(d.getHours())+':'+p(d.getMinutes())+':'+p(d.getSeconds()));}else{clockNow();}}";
  html += "function fresh(){return (Date.now()-lastMsg)<9000;}";
  html += "function render(){";
  html += " S('sM',brokerOn?'已连接':'未连接');C('dM',brokerOn?'dot d-on':'dot d-off');";
  html += " const f=fresh();S('sW',lastMsg>0?(f?'实时':'延迟'):'等待');C('dW',(lastMsg>0&&f)?'dot d-on':'dot d-off');";
  html += " const cs=Math.floor((Date.now()-pageStart)/1000);S('fUp',Math.floor(cs/60)+'分'+String(cs%60).padStart(2,'0')+'秒');";
  html += " if(lastMsg===0){S('aEm','📡');S('aTx','已连接消息总线，等待检测端上报数据…');C('advBar','adv adv-g');S('aSeg','--');}";
  html += " else{const a=advice(D);S('aEm',a[0]);S('aTx',a[1]);C('advBar','adv '+a[2]);const ts=D.sen.dht?('温度'+segTemp(D.temp)):'温度未知';S('aSeg',ts+' · '+segAir(D.air)+' · '+segRain(D.rain));}";
  html += " if(D.sen.dht){if(P.temp!==undefined&&P.temp!==D.temp)pulse('cTemp');S('vTemp',D.temp);S('eTemp',icTemp(D.temp));C('cTemp','big '+(D.temp<18?'bg-blue':(D.temp>26?'bg-orange':'bg-green')));S('tTemp',D.temp<18?'偏低':(D.temp>26?'偏高':'适宜'));}";
  html += " else{S('vTemp','--');C('cTemp','big bg-gray');S('tTemp','无数据');}";
  html += " if(D.sen.dht){if(P.hum!==undefined&&P.hum!==D.hum)pulse('cHum');S('vHum',D.hum);S('eHum',icHum(D.hum));C('cHum','big '+(D.hum<40?'bg-orange':(D.hum>65?'bg-blue':'bg-green')));S('tHum',D.hum<40?'干燥':(D.hum>65?'潮湿':'适宜'));}";
  html += " else{S('vHum','--');C('cHum','big bg-gray');S('tHum','无数据');}";
  html += " if(D.sen.sgp){if(P.co2!==undefined&&P.co2!==D.co2)pulse('cCO2');S('vCO2',D.co2);S('eCO2',icCO2(D.co2));C('cCO2','big '+(D.co2<=600?'bg-green':(D.co2<=1000?'bg-blue':(D.co2<=1500?'bg-orange':'bg-red'))));S('tCO2',D.co2<=600?'优':(D.co2<=1000?'良':(D.co2<=1500?'偏高':'过高')));}";
  html += " else{S('vCO2','--');C('cCO2','big bg-gray');S('tCO2','无数据');}";
  html += " if(lastMsg>0){S('vRain',D.rain);S('eRain',icRain(D.rain));S('vRainAdc',D.rainAdc===undefined?'--':D.rainAdc);C('cRain','big '+(D.rain==='无雨'?'bg-green':(D.rain==='小雨'?'bg-blue':(D.rain==='中雨'?'bg-orange':'bg-red'))));}";
  html += " else{S('vRain','--');S('vRainAdc','--');C('cRain','big bg-gray');}";
  html += " if(D.sen.sgp){S('vTVOC',D.tvoc);smSt('cTVOC','tTVOC',true,(D.tvoc<=50?'sl-green':(D.tvoc<=100?'sl-blue':(D.tvoc<=200?'sl-orange':'sl-red'))),(D.tvoc<=50?'清新':(D.tvoc<=100?'正常':(D.tvoc<=200?'偏高':'过高'))));}";
  html += " else{S('vTVOC','--');smSt('cTVOC','tTVOC',false,'sl-gray','');}";
  html += " if(D.sen.bme){S('vPress',D.press);smSt('cPress','tPress',true,(D.press<" + String(pressLo, 0) + "?'sl-orange':(D.press>" + String(pressHi, 0) + "?'sl-orange':'sl-green')),(D.press<" + String(pressLo, 0) + "?'偏低':(D.press>" + String(pressHi, 0) + "?'偏高':'正常')));}";
  html += " else{S('vPress','--');smSt('cPress','tPress',false,'sl-gray','');}";
  html += " if(D.sen.bme){S('vAlt',D.alt);smSt('cAlt','tAlt',true,'sl-blue','换算值');S('rAlt','由本站气压 '+D.press+' hPa 换算（基准 " + String(REF_SEA_PRESSURE, 0) + " hPa）');}";
  html += " else{S('vAlt','--');smSt('cAlt','tAlt',false,'sl-gray','');S('rAlt','由本站气压按标准大气换算，会随天气波动');}";
  html += " P=Object.assign({},D);}";

  // 分段评价
  html += "function segTemp(v){return v<10?'寒冷':(v<18?'偏凉':(v<=26?'适宜':(v<=32?'偏热':'炎热')));}";
  html += "function segAir(s){return s==='优'?'空气清新':(s==='良'?'空气良好':(s==='中'?'空气有点闷':(s==='差'?'空气浑浊':'传感器离线')));}";
  html += "function segRain(s){return s==='无雨'?'没有下雨':(s==='小雨'?'有小雨':(s==='中雨'?'正在下雨':'雨很大'));}";

  // 图标随数值变化
  html += "function icTemp(v){return v<18?'🥶':(v>26?'🥵':'🌡');}";
  html += "function icHum(v){return v<40?'🏜️':(v>65?'🌊':'💧');}";
  html += "function icCO2(v){return v<=1000?'💨':'🌫️';}";
  html += "function icRain(s){return s==='无雨'?'☀️':(s==='小雨'?'🌦️':(s==='中雨'?'🌧️':'⛈️'));}";

  // 天气文字 → emoji（网页端中文无压力）

  // 顶部主句：取最严重的一项
  html += "function advice(d){";
  html += " if(d.air==='差')return['😷','空气比较浑浊，记得开窗通风','adv-r'];";
  html += " if(d.rain==='大雨')return['⛈️','外面雨不小，出门记得带伞','adv-o'];";
  html += " if(d.sen.dht&&d.temp<10)return['🥶','气温偏低，注意添件外套','adv-o'];";
  html += " if(d.sen.dht&&d.temp>32)return['🥵','天气炎热，记得多喝水','adv-o'];";
  html += " if(d.air==='中')return['😐','空气有点闷，建议开窗透透气','adv-o'];";
  html += " if(d.rain!=='无雨')return['🌦️','有雨，出门记得带伞','adv-o'];";
  html += " return['😊','今天天气不错，适合户外活动','adv-g'];}";

  // 次卡统一设置：顶部色条 + 状态标签
  html += "function smSt(id,tid,ok,cls,txt){";
  html += " C(id,'sm '+(ok?cls:'sl-gray'));";
  html += " S(tid,ok?txt:'无数据');";
  html += " C(tid,'tg '+(ok?(cls==='sl-green'?'tg-g':(cls==='sl-blue'?'tg-b':(cls==='sl-orange'?'tg-o':'tg-r'))):'tg-n'));}";

  // 断网/检测端离线共用画面：数值与状态胶囊全部清空为 --（页面保持彩色，不做灰化，观感更安静）
  // 注意：不碰 HIST / chartData —— 弹窗里的历史曲线原样保留，重连后实时点继续追加
  html += "function lostUI(){";
  html += " ['vTemp','vHum','vCO2','vRain','vRainAdc','vTVOC','vPress','vAlt'].forEach(function(i){S(i,'--');});";
  html += " ['tTemp','tHum','tCO2','tRain','tTVOC','tPress','tAlt'].forEach(function(i){S(i,'--');});";
  html += " S('sM',brokerOn?'已连接':'未连接');C('dM',brokerOn?'dot d-on':'dot d-off');";
  html += " S('sW',brokerOn?'无数据':'未连接');C('dW','dot d-off');}";

  // ===== MQTT 连接（替代原 /json 轮询）：浏览器经 WebSocket 连公网 Broker，与显示端共用同一总线 =====
  html += "function connectMQTT(){";
  html += " try{cli=mqtt.connect(BROKER,{clientId:'wx_'+Math.random().toString(16).slice(2),clean:true,connectTimeout:8000,reconnectPeriod:3000});}catch(e){lostUI();S('aEm','📡');S('aTx','无法连接消息服务器，正在重试…');C('advBar','adv adv-r');return;}";
  html += " cli.on('connect',function(){brokerOn=true;cli.subscribe('weather/#',function(err){if(!err){clockNow();render();}});S('aEm','😊');S('aTx','已连接气象消息总线，数据实时更新');C('advBar','adv adv-g');});";
  html += " cli.on('message',function(t,p){onMsg(t,p);});";
  html += " cli.on('close',function(){brokerOn=false;lostUI();S('aEm','📡');S('aTx','与气象消息总线失去连接，正在重连…');C('advBar','adv adv-r');S('aSeg','页面会自动重试，恢复后数据继续更新');});";
  html += " cli.on('error',function(){brokerOn=false;lostUI();});";
  html += " }";
  // 看门狗：每 4 秒检查一次。只要"没连上"或"连上但超 9 秒没数据"，数值就全部清成 --
  html += "function watchDog(){if(!brokerOn){lostUI();S('aEm','📡');S('aTx','与气象消息总线失去连接，正在重连…');C('advBar','adv adv-r');S('aSeg','页面会自动重试，恢复后数据继续更新');return;}";
  html += " if(!fresh()){lostUI();S('sW','延迟');C('dW','dot d-off');S('aEm','⏳');S('aTx','已连接但暂无数据，检测端可能离线');C('advBar','adv adv-o');}}";

  // ===== 曲线弹窗（替代 /chart 跳转）：历史来自 weather/history，实时来自 MQTT 直播流 =====
  html += "const CHMAP={temp:['温度','℃','#ff4444',0,50,1],hum:['湿度','%','#2196F3',0,100,1],co2:['CO₂ 浓度','ppm','#00C853',400,1200,0],tvoc:['TVOC 浓度','ppb','#FF9800',0,300,0],press:['气压','hPa','#9C27B0'," + String(pressLo, 0) + "-30," + String(pressHi, 0) + "+30,1],alt:['海拔','m','#795548',LOCAL_ALT-120,LOCAL_ALT+120,1],rain:['雨量 AO 读数','','#0091EA',0,4095,0]};";
  html += "function go(t){openChart(t);}";
  html += "function openChart(t){const m=CHMAP[t];if(!m)return;chartSel=t;chartDec=m[5];";
  html += " S('mTitle',m[0]+' 实时曲线');S('mUnit',m[1]);document.documentElement.style.setProperty('--mc',m[2]);";
  html += " chartData=[];chartSeed();document.getElementById('modal').classList.add('show');drawChart();}";
  html += "function closeChart(){chartSel=null;document.getElementById('modal').classList.remove('show');}";
  // 用 weather/history 的快照为当前变量铺底
  html += "function chartSeed(){if(!HIST||!chartSel)return;const ep=HIST.ep,v=HIST[chartSel];if(!ep||!v)return;chartData=[];for(let i=0;i<ep.length;i++){if(v[i]===undefined||isNaN(v[i]))continue;chartData.push({ep:ep[i],v:v[i]});}updateChartStat();}";
  // 实时点追加
  html += "function chartPush(ep,v){if(!chartSel||v===undefined)return;if(ep<=0)ep=Math.floor(Date.now()/1000);chartData.push({ep:ep,v:v});if(chartData.length>300)chartData.shift();drawChart();updateChartStat();}";
  html += "function parseHist(p){const lines=p.split('\\n');if(lines.length<2)return;const H={ep:[],temp:[],hum:[],co2:[],tvoc:[],press:[],alt:[],rain:[]};for(let i=1;i<lines.length;i++){const r=lines[i].trim();if(!r)continue;const f=r.split(',');if(f.length<8)continue;H.ep.push(+f[0]);H.temp.push(+f[1]);H.hum.push(+f[2]);H.co2.push(+f[3]);H.tvoc.push(+f[4]);H.press.push(+f[5]);H.alt.push(+f[6]);H.rain.push(+f[7]);}HIST=H;}";
  html += "function ftime(ms){const d=new Date(ms);const p=function(x){return String(x).padStart(2,'0');};return p(d.getHours())+':'+p(d.getMinutes())+':'+p(d.getSeconds());}";
  html += "function h2r(hx,a){const nn=parseInt(hx.slice(1),16);return 'rgba('+((nn>>16)&255)+','+((nn>>8)&255)+','+(nn&255)+','+a+')';}";
  html += "function updateChartStat(){const n=chartData.length;S('mN',n);if(!n){S('mCur','--');S('mMin','--');S('mMax','--');S('mAvg','--');return;}let s=0,mn=chartData[0].v,mx=chartData[0].v;for(let i=0;i<n;i++){const x=chartData[i].v;s+=x;if(x<mn)mn=x;if(x>mx)mx=x;}const last=chartData[n-1].v;S('mCur',last.toFixed(chartDec));S('mMin',mn.toFixed(chartDec));S('mMax',mx.toFixed(chartDec));S('mAvg',(s/n).toFixed(chartDec));}";
  html += "function drawChart(){const cv=document.getElementById('mCv');if(!cv)return;const ctx=cv.getContext('2d');const m=CHMAP[chartSel];if(!m)return;const YMIN=m[3],YMAX=m[4],CLR=m[2];";
  html += " const r=window.devicePixelRatio||1,w=cv.clientWidth,h=cv.clientHeight;cv.width=w*r;cv.height=h*r;ctx.setTransform(r,0,0,r,0,0);ctx.clearRect(0,0,w,h);";
  html += " const L=58,R=26,T=30,B=30;const X=function(i){return L+(w-L-R)*i/Math.max(1,chartData.length-1);};const Y=function(v){return T+(h-T-B)*(1-(v-YMIN)/(YMAX-YMIN||1));};";
  html += " if(chartData.length){ctx.font='12px sans-serif';ctx.textBaseline='middle';ctx.textAlign='right';const yd=(YMAX-YMIN>60)?0:(YMAX-YMIN>6?1:2);for(let i=0;i<=4;i++){const v=YMIN+(YMAX-YMIN)*i/4,y=Y(v);ctx.strokeStyle='#eef2f8';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(L,y);ctx.lineTo(w-R,y);ctx.stroke();ctx.fillStyle='#8a94a6';ctx.fillText(v.toFixed(yd),L-8,y);}";
  html += "  ctx.beginPath();ctx.moveTo(X(0),Y(chartData[0].v));for(let i=1;i<chartData.length;i++)ctx.lineTo(X(i),Y(chartData[i].v));ctx.lineTo(X(chartData.length-1),h-B);ctx.lineTo(X(0),h-B);ctx.closePath();ctx.fillStyle=h2r(CLR,.12);ctx.fill();";
  html += "  ctx.beginPath();ctx.moveTo(X(0),Y(chartData[0].v));for(let i=1;i<chartData.length;i++)ctx.lineTo(X(i),Y(chartData[i].v));ctx.strokeStyle=CLR;ctx.lineWidth=2.4;ctx.stroke();";
  html += "  const stp=Math.max(1,Math.ceil(chartData.length/8));for(let i=0;i<chartData.length;i+=stp){ctx.beginPath();ctx.arc(X(i),Y(chartData[i].v),3,0,7);ctx.fill();}";
  html += "  const li=chartData.length-1;ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(X(li),Y(chartData[li].v),6,0,7);ctx.fill();ctx.fillStyle=CLR;ctx.beginPath();ctx.arc(X(li),Y(chartData[li].v),4,0,7);ctx.fill();";
  html += "  ctx.fillStyle='#8a94a6';ctx.textAlign='center';ctx.textBaseline='bottom';const step=Math.max(1,Math.ceil(chartData.length/6));for(let i=0;i<chartData.length;i+=step)ctx.fillText(ftime(chartData[i].ep*1000),X(i),h-B+14);}";
  html += " cv._chart={X:X,Y:Y,T:T,B:B,H:h};}";
  html += "document.getElementById('mCv').addEventListener('mousemove',function(e){const cv=document.getElementById('mCv');const c=cv._chart;if(!c||!chartData.length)return;const rect=cv.getBoundingClientRect();const px=e.clientX-rect.left;let b=-1,bd=1e9;for(let i=0;i<chartData.length;i++){const d=Math.abs(c.X(i)-px);if(d<bd){bd=d;b=i;}}if(b<0)return;const x=c.X(b),y=c.Y(chartData[b].v),T=c.T,B=c.B,h=c.H,w=cv.clientWidth,CLR=CHMAP[chartSel][2];const ctx=cv.getContext('2d');drawChart();ctx.save();ctx.strokeStyle=h2r(CLR,.5);ctx.setLineDash([5,4]);ctx.beginPath();ctx.moveTo(x,T);ctx.lineTo(x,h-B);ctx.stroke();ctx.setLineDash([]);ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(x,y,7,0,7);ctx.fill();ctx.fillStyle=CLR;ctx.beginPath();ctx.arc(x,y,5,0,7);ctx.fill();const un=CHMAP[chartSel][1]?(' '+CHMAP[chartSel][1]):'';const t1=chartData[b].v.toFixed(chartDec)+un,t2=ftime(chartData[b].ep*1000);ctx.font='bold 13px sans-serif';const bw=Math.max(ctx.measureText(t1).width,ctx.measureText(t2).width)+18,bh=40;let bx=x+12;if(bx+bw>w-4)bx=x-12-bw;if(bx<4)bx=4;let by=y-bh-14;if(by<4)by=4;if(by+bh>h-B-2)by=y+16;if(by+bh>h-2)by=h-bh-2;ctx.fillStyle='rgba(255,255,255,.97)';ctx.strokeStyle=CLR;ctx.lineWidth=1.4;ctx.beginPath();ctx.rect(bx,by,bw,bh);ctx.fill();ctx.stroke();ctx.textAlign='left';ctx.textBaseline='middle';ctx.fillStyle=CLR;ctx.font='bold 13px sans-serif';ctx.fillText(t1,bx+9,by+13);ctx.fillStyle='#8a94a6';ctx.font='12px sans-serif';ctx.fillText(t2,bx+9,by+28);ctx.restore();});";
  html += "document.getElementById('mCv').addEventListener('mouseleave',function(){if(chartSel)drawChart();});";
  // 纯前端 CSV 导出（不依赖 /csv 接口，避免需同网）
  html += "function exportChartCSV(){if(!HIST||!chartSel)return;const ep=HIST.ep,v=HIST[chartSel];if(!ep||!v)return;let s='time,'+CHMAP[chartSel][0]+'\\n';for(let i=0;i<ep.length;i++){if(v[i]===undefined||isNaN(v[i]))continue;s+=ftime(ep[i]*1000)+','+v[i]+'\\n';}const blob=new Blob([s],{type:'text/csv'});const url=URL.createObjectURL(blob);const a=document.createElement('a');a.href=url;a.download=chartSel+'_history.csv';a.click();setTimeout(function(){URL.revokeObjectURL(url);},1000);}";
  html += "window.addEventListener('resize',function(){if(chartSel)drawChart();});";
  html += "setInterval(watchDog,4000);setInterval(clockTick,1000);";
  html += "clockNow();connectMQTT();";
  html += "</script></body></html>";

  server.send(200, "text/html", html);
}

// ===================== 十二、历史数据接口 =====================
void handleHistory()
{
  String t = server.hasArg("type") ? server.arg("type") : String("temp");

  String j = "{\"now\":" + String(millis() / 1000) + ",\"t\":[";
  for (uint16_t i = 0; i < histCount; i++)
  {
    uint8_t k = (uint8_t)((histCount < HIST_LEN) ? i : (histIdx + i) % HIST_LEN);
    if (i) j += ",";
    j += String(histTime[k]);
  }
  j += "],\"v\":[";
  for (uint16_t i = 0; i < histCount; i++)
  {
    uint8_t k = (uint8_t)((histCount < HIST_LEN) ? i : (histIdx + i) % HIST_LEN);
    if (i) j += ",";
    float v = 0;
    if      (t == "temp")  v = histTemp[k];
    else if (t == "hum")   v = histHum[k];
    else if (t == "co2")   v = histCO2[k];
    else if (t == "tvoc")  v = histTVOC[k];
    else if (t == "press") v = histPress[k];
    else if (t == "alt")   v = histAlt[k];
    else if (t == "rain")  v = histRain[k];
    j += String(v, 1);
  }
  j += "]}";
  server.send(200, "application/json", j);
}

// ===================== 十三、CSV 导出 =====================
String rainLevelFromAdc(int adc)
{
  if (adc > 3500) return "无雨";
  if (adc > 2500) return "小雨";
  if (adc > 1500) return "中雨";
  return "大雨";
}
String airLevelFrom(uint16_t c, uint16_t tv)
{
  if (c <= 600  && tv <= 50)  return "优";
  if (c <= 1000 && tv <= 100) return "良";
  if (c <= 1500 && tv <= 200) return "中";
  return "差";
}

void handleCSV()
{
  server.sendHeader("Content-Disposition", "attachment; filename=station_data.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv; charset=utf-8", "");
  server.sendContent("\xEF\xBB\xBF");   // UTF-8 BOM，避免 Excel 打开中文表头乱码
  server.sendContent("序号,运行时间(秒),温度(℃),湿度(%),CO2(ppm),TVOC(ppb),气压(hPa),海拔(m),雨量ADC,雨量等级,空气质量\n");

  char line[170];
  for (uint16_t i = 0; i < histCount; i++)
  {
    uint8_t k = (uint8_t)((histCount < HIST_LEN) ? i : (histIdx + i) % HIST_LEN);
    snprintf(line, sizeof(line), "%u,%lu,%.1f,%.1f,%.0f,%.0f,%.1f,%.1f,%.0f,%s,%s\n",
             i + 1, (unsigned long)histTime[k],
             histTemp[k], histHum[k], histCO2[k], histTVOC[k],
             histPress[k], histAlt[k], histRain[k],
             rainLevelFromAdc((int)histRain[k]).c_str(),
             airLevelFrom((uint16_t)histCO2[k], (uint16_t)histTVOC[k]).c_str());
    server.sendContent(line);
  }
  server.sendContent("");
}

// ===================== 十四、WiFi 事件回调 =====================
void WiFiEvent(WIFI_EVT_T event)
{
  switch (event)
  {
  case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
    if (wifi_connected)
    {
      Serial.println("WiFi 已断开，等待自动重连");
      wifi_connected = false;
    }
    break;
  case ARDUINO_EVENT_WIFI_STA_GOT_IP:
    Serial.print("WiFi 已连接，IP：");
    Serial.println(WiFi.localIP());
    wifi_connected = true;
    MDNS.end();
    if (MDNS.begin("esp32station"))
    {
      Serial.println("mDNS 已启动：esp32station.local");
    }
    mqtt.disconnect();
    break;
  default:
    break;
  }
}

// ===================== 十五、MQTT 连接维持 =====================
void reconnect_mqtt()
{
  if (!wifi_connected) return;
  if (mqtt.connected()) return;

  static unsigned long last_retry = 0;
  if (millis() - last_retry < 3000) return;
  last_retry = millis();

  char client_id[32];
  // 用芯片 MAC 生成固定 clientId：重连时 Broker 认得是同一台设备，
  // 不会像 random() 那样每次都换身份、反复踢掉旧会话
  uint64_t mac = ESP.getEfuseMac();
  snprintf(client_id, sizeof(client_id), "ESP32WS_%04X%04X",
           (uint16_t)(mac >> 32), (uint16_t)(mac & 0xFFFF));
  Serial.print("正在连接 MQTT 服务器...");
  if (mqtt.connect(client_id))
  {
    Serial.println("成功");
  }
  else
  {
    Serial.print("失败，错误码：");
    Serial.println(mqtt.state());
  }
}