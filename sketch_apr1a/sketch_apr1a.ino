#include <Arduino.h>
#include <WiFi.h>
#include <WiFiAP.h>
#include <Wire.h>
#include "MS5837.h"

#define IN1 17
#define IN2 18
#define encoderA 5
#define encoderB 4
MS5837 sensor;
float depthoffset = 0;

// ---------------- 状态机 ----------------
enum DiveState {
  STATE_IDLE,
  STATE_CONTROL
};

DiveState currentState = STATE_IDLE;
float debugTargetDepth = 0.5;

// ==============================================
// MPC 控制器
// ==============================================
#define MPC_STEP 10
typedef struct {
  float Q;    // 深度误差权重
  float R;    // 控制量权重
  float dt;   // 控制周期
  float x;    // 当前深度误差
  float v;    // 当前运动速度（核心：模拟吸水后的加速）
  float last_u; // 上一时刻输出
  float output; // 最终控制输出
} MPC_Controller;

MPC_Controller mpc;

// ---------------- 硬件参数 ----------------
const float lead = 4.0;
const int pulsePerTurn = 1560;
const float mmPerPulse = lead / pulsePerTurn;
volatile long pulseCount = 0;
volatile long lastAState = 0;
volatile long lastBState = 0;
const int pwmFreq = 256;
const int pwmResolution = 8;

// ---------------- 时序 ----------------
unsigned long lastSensorGetTime = 0;
unsigned long lastControlTime = 0;
const unsigned long sensorGetInterval = 5;
const unsigned long controlInterval = 5;
float currentDepth = 0.0;
float currentTemp = 0.0;

// ---------------- WiFi ----------------
const char *ssid = "OUC_FLOAT_DEBUG";
const char *password = "12345678";
WiFiServer server(80);

// ---------------- 函数声明 ----------------
void sendDebugPage(WiFiClient &client);
void applyNewParams(String &req);
void IRAM_ATTR onEncoderAChange();
void MPC_Run(MPC_Controller *ctrl, float err);
void Init_MPC(MPC_Controller *ctrl);
void controlMotor(int speed);
void sensorAdjust();
void get_depth();
void depthControl(MPC_Controller* mpc, float targetDepth);

// ==============================================
// MPC 初始化
// ==============================================
void Init_MPC(MPC_Controller *ctrl) {
  ctrl->dt = 0.005f;    // 控制周期
  ctrl->Q = 500.0f;     // 加大：优先修正深度
  ctrl->R = 2.0f;       // 减小：允许快速动作
  ctrl->x = 0;          // 初始误差
  ctrl->v = 0;          // 初始速度
  ctrl->last_u = 0;     // 初始输出
  ctrl->output = 0;
}


void MPC_Run(MPC_Controller *ctrl, float err) {
  // 1. 更新当前状态
  ctrl->x = err;
  const float learning_rate = 0.12f;  // 优化步长
  float u_opt = ctrl->last_u;

  // 2. 保存当前状态，用于滚动预测（不破坏原始值）
  float pred_x = ctrl->x;
  float pred_v = ctrl->v;

  // 3. MPC滚动优化：预测未来10步，计算最优输出
  for (int step = 0; step < MPC_STEP; step++) {
    // --------------------------
    // 🔥 核心：二阶离散模型（浮标加速运动公式）
    // 预测下一时刻：深度、速度（完全模拟吸水后的惯性加速）
    // --------------------------
    float next_x = pred_x + pred_v * ctrl->dt + 0.5f * ctrl->dt * ctrl->dt * u_opt;
    float next_v = pred_v + ctrl->dt * u_opt;

    // 计算梯度：修正未来深度误差 + 限制动作幅度
    float grad = 2 * ctrl->Q * next_x + 2 * ctrl->R * (u_opt - ctrl->last_u);
    
    // 更新最优输出
    u_opt -= learning_rate * grad;
    u_opt = constrain(u_opt, -80, 80);

    // 滚动：更新预测状态
    pred_x = next_x;
    pred_v = next_v;
  }

  // 4. 输出最终结果 + 更新速度（关键：记录运动惯性）
  ctrl->output = u_opt;
  ctrl->v = pred_v;  // 保存预测的速度，模拟加速惯性！
  ctrl->last_u = u_opt;
}

// ---------------- 电机驱动 ----------------
void controlMotor(int speed) {
  if (speed > 0) {
    digitalWrite(IN2, HIGH);
    ledcWrite(IN1, constrain(255 - speed - 20, 0, 255));
  } else if (speed < 0) {
    digitalWrite(IN2, LOW);
    ledcWrite(IN1, constrain(-speed + 50, 0, 255));
  } else {
    digitalWrite(IN2, LOW);
    ledcWrite(IN1, 0);
  }
}

// ---------------- 传感器 ----------------
void sensorAdjust() {
  float depthsum = 0;
  for (int i = 0; i < 10; i++) {
    sensor.read();
    depthsum += sensor.depth();
    delay(10);
  }
  depthoffset = depthsum / 10;
}

void get_depth() {
  if (millis() - lastSensorGetTime >= sensorGetInterval) {
    sensor.read();
    currentDepth = sensor.depth() - depthoffset;
    currentTemp = sensor.temperature();
    lastSensorGetTime = millis();
  }
}

// ---------------- 深度控制 ----------------
void depthControl(MPC_Controller* mpc, float targetDepth) {
  if (millis() - lastControlTime >= controlInterval) {
    float e = targetDepth - currentDepth;
    int16_t err = constrain(e * 400, -500, 500);
    MPC_Run(mpc, err);
    controlMotor(constrain(mpc->output, -255, 255));
    lastControlTime = millis();
  }
}

// ---------------- 初始化 ----------------
void setup() {
  Serial.begin(115200);
  pinMode(IN2, OUTPUT);
  ledcAttach(IN1, pwmFreq, pwmResolution);

  pinMode(encoderA, INPUT_PULLUP);
  pinMode(encoderB, INPUT_PULLUP);
  attachInterrupt(digitalRead(encoderA), onEncoderAChange, CHANGE);
  attachInterrupt(digitalRead(encoderB), onEncoderAChange, CHANGE);

  Wire.begin(37, 36);
  while (!sensor.init()) {
    Serial.println("MS5837 初始化失败");
    delay(1000);
  }
  sensor.setModel(MS5837::MS5837_30BA);
  sensor.setFluidDensity(997);
  sensorAdjust();

  WiFi.softAP(ssid, password);
  server.begin();
  Init_MPC(&mpc);

  Serial.println("系统启动完成 (纯MPC控制)");
  Serial.print("WiFi IP: ");
  Serial.println(WiFi.softAPIP());
}

// ---------------- 主循环 ----------------
void loop() {
  get_depth();

  WiFiClient client = server.available();
  if (client) {
    String req = "";
    bool currentLineIsBlank = true;
    while (client.connected() && client.available()) {
      char c = client.read();
      req += c;
      if (c == '\n' && currentLineIsBlank) break;
      currentLineIsBlank = (c == '\n');
    }

    // 🔥 修复1：统一浮点数格式，彻底解决数据错位
    if (req.indexOf("GET /pos") >= 0) {
      client.println("HTTP/1.1 200 OK");
      client.println("Content-type:text/plain");
      client.println("Access-Control-Allow-Origin: *");
      client.println();
      client.printf("%.2f,%.2f,%.3f,%d,%.2f,%.2f,%.2f",
                    pulseCount * mmPerPulse, currentTemp, currentDepth,
                    currentState, debugTargetDepth, mpc.Q, mpc.R);
    } 
    else if (req.indexOf("GET /set") >= 0) {
      applyNewParams(req);
      client.println("HTTP/1.1 200 OK");
      client.println("Content-type:text/plain");
      client.println();
    } 
    else {
      sendDebugPage(client);
    }
    client.stop();
  }

  currentState == STATE_IDLE ? controlMotor(0) : depthControl(&mpc, debugTargetDepth);

  static unsigned long t = 0;
  if (millis() - t > 100) {
    Serial.printf("目标:%.2f 当前:%.3f MPC:%.1f  Q:%.1f  R:%.1f\n", 
                 debugTargetDepth, currentDepth, mpc.output, mpc.Q, mpc.R);
    t = millis();
  }
}

// ==============================================
// 修复2：网页逻辑（彻底解决刷新变0.9的问题）
// ==============================================
void sendDebugPage(WiFiClient &client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-type:text/html; charset=utf-8");
  client.println();
  
  client.println("<!DOCTYPE html><html><head>");
  client.println("<meta name='viewport' content='width=device-width, initial-scale=1.0'>");
  client.println("<title>浮标MPC调试台</title>");
  client.println("<style>");
  client.println("body{font-family:'Segoe UI',sans-serif;background:#f4f4f9;margin:0;padding:20px;color:#333;}");
  client.println(".container{max-width:800px;margin:auto;background:white;padding:20px;border-radius:12px;box-shadow:0 4px 12px rgba(0,0,0,0.1);}");
  client.println("h1{text-align:center;color:#2c3e50;}");
  client.println(".card{background:#ecf0f1;padding:15px;margin:15px 0;border-radius:8px;}");
  client.println(".row{display:flex;justify-content:space-between;align-items:center;margin:10px 0;}");
  client.println(".label{font-weight:bold;width:140px;}");
  client.println("input[type='number']{width:180px;padding:8px;text-align:center;border:1px solid #bdc3c7;border-radius:4px;font-size:16px;}");
  client.println(".btn-group{display:flex;gap:10px;justify-content:center;margin-top:20px;}");
  client.println("button{padding:12px 24px;border:none;border-radius:6px;color:white;font-size:16px;cursor:pointer;}");
  client.println(".btn-start{background:#27ae60;}");
  client.println(".btn-stop{background:#e74c3c;}");
  client.println(".data-row{display:flex;justify-content:space-around;font-size:18px;margin:20px 0;background:#34495e;color:white;padding:15px;border-radius:8px;}");
  client.println(".data-val{font-size:24px;font-weight:bold;margin-top:5px;}");
  client.println(".depth-bar{width:100%;height:300px;border-left:2px solid #333;border-bottom:2px solid #333;position:relative;margin-top:20px;}");
  client.println(".water-line{position:absolute;bottom:0;left:0;width:100%;height:0;background:rgba(52, 152, 219, 0.5);transition:height 0.1s;}");
  client.println(".target-line{position:absolute;left:0;width:100%;border-top:2px dashed #e74c3c;transition:bottom 0.3s;}");
  client.println("</style></head><body>");
  
  client.println("<div class='container'>");
  client.println("<h1>🛠️ 浮标 MPC 调试控制台</h1>");
  
  client.println("<div class='data-row'>");
  client.println("<div>当前深度<br><span class='data-val' id='d_val'>--</span> m</div>");
  client.println("<div>目标深度<br><span class='data-val' id='t_val'>--</span> m</div>");
  client.println("<div>状态<br><span class='data-val' id='s_val'>--</span></div>");
  client.println("<div>水温<br><span class='data-val' id='temp_val'>--</span>°C</div>");
  client.println("</div>");

  client.println("<div class='depth-bar'>");
  client.println("<div class='target-line' id='targetLine'></div>");
  client.println("<div class='water-line' id='waterLine'></div>");
  client.println("<div style='position:absolute;right:5px;bottom:0;'>0m</div>");
  client.println("<div style='position:absolute;right:5px;top:0;'>3m</div>");
  client.println("</div>");

  client.println("<div class='card'><h3>MPC 参数调节</h3>");
  client.println("<div class='row'><span class='label'>Q (跟踪精度):</span><input type='number' id='q_num' step='10' onchange='sendParams()'></div>");
  client.println("<div class='row'><span class='label'>R (运行平滑):</span><input type='number' id='r_num' step='0.5' onchange='sendParams()'></div>");
  client.println("<div class='row'><span class='label'>目标深度 (m):</span><input type='number' id='target_num' step='0.05' onchange='sendParams()'></div>");
  client.println("</div>");

  client.println("<div class='btn-group'>");
  client.println("<button class='btn-start' onclick='startMPC()'>▶ 启动MPC</button>");
  client.println("<button class='btn-stop' onclick='stopMPC()'>⏹ 停止</button>");
  client.println("</div>");
  
  client.println("</div>");

  // 🔥 修复3：JS核心逻辑（启动+刷新永久保留Q值，绝不变成0.9）
  client.println("<script>");
  client.println("function sendParams(){");
  client.println("  const q = document.getElementById('q_num').value;");
  client.println("  const r = document.getElementById('r_num').value;");
  client.println("  const target = document.getElementById('target_num').value;");
  client.println("  fetch(`/set?q=${q}&r=${r}&target=${target}`);");
  client.println("}");
  // 启动MPC时同步所有参数，彻底解决参数丢失
  client.println("function startMPC(){ sendParams(); fetch('/set?mode=1'); }");
  client.println("function stopMPC(){ fetch('/set?mode=0'); }");
  client.println("setInterval(()=>{");
  client.println("  fetch('/pos').then(res=>res.text()).then(data=>{");
  client.println("    const p = data.split(',');");
  client.println("    document.getElementById('temp_val').innerText = p[1];");
  client.println("    document.getElementById('d_val').innerText = p[2];");
  client.println("    document.getElementById('s_val').innerText = p[3]==1 ? '运行中' : '待机';");
  // 🔥 修复4：仅解析有效浮点数，拒绝错误的0.9赋值
  client.println("    const validQ = parseFloat(p[5]) || document.getElementById('q_num').value;");
  client.println("    const validR = parseFloat(p[6]) || document.getElementById('r_num').value;");
  client.println("    if(!document.activeElement.id.includes('num')){");
  client.println("      document.getElementById('target_num').value = p[4];");
  client.println("      document.getElementById('q_num').value = validQ;");
  client.println("      document.getElementById('r_num').value = validR;");
  client.println("    }");
  client.println("    const maxH = 300; const maxDepth = 3.0;");
  client.println("    document.getElementById('waterLine').style.height = (p[2]/maxDepth * maxH) + 'px';");
  client.println("    document.getElementById('targetLine').style.bottom = (p[4]/maxDepth * maxH) + 'px';");
  client.println("    document.getElementById('t_val').innerText = p[4];");
  client.println("  });");
  client.println("}, 200);");
  client.println("</script></body></html>");
}

// ==============================================
// 参数解析
// ==============================================
void applyNewParams(String &req) {
  int idx;
  if ((idx = req.indexOf("q=")) != -1)  mpc.Q = req.substring(idx + 2).toFloat();
  if ((idx = req.indexOf("r=")) != -1)  mpc.R = req.substring(idx + 2).toFloat();
  if ((idx = req.indexOf("target=")) != -1) debugTargetDepth = constrain(req.substring(idx + 7).toFloat(), 0, 3);

  if ((idx = req.indexOf("mode=")) != -1) {
    currentState = (req.substring(idx+5).toInt() == 1) ? STATE_CONTROL : STATE_IDLE;
    if(currentState == STATE_CONTROL) mpc.last_u = 0;
  }
}