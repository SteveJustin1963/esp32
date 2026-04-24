# Wolframscript + ESP32 Machine Control

Three practical architectures depending on what you need.

---

## Architecture 1: Serial (USB) — Simplest

ESP32 sends sensor data over USB serial, wolframscript reads and responds.

**ESP32 side (Arduino):**
```cpp
void loop() {
  float temp = readSensor();
  Serial.println(temp);           // send data to PC

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    if (cmd == "ON") digitalWrite(RELAY_PIN, HIGH);
    if (cmd == "OFF") digitalWrite(RELAY_PIN, LOW);
  }
  delay(500);
}
```

**Wolframscript side (Linux PC):**
```mathematica
port = DeviceOpen["Serial", {"/dev/ttyUSB0", "BaudRate" -> 115200}];

Do[
  line = DeviceRead[port, "Line"];
  temp = ToExpression[line];
  Print["Temp: ", temp];

  (* control logic *)
  If[temp > 30.0,
    DeviceWrite[port, "ON\n"],
    DeviceWrite[port, "OFF\n"]
  ],
  {100}
]

DeviceClose[port];
```

---

## Architecture 2: WiFi/HTTP — More Powerful

ESP32 acts as HTTP server, wolframscript calls it over your LAN.

**ESP32 side:**
```cpp
server.on("/sensor", HTTP_GET, [](AsyncWebServerRequest *req){
  req->send(200, "text/plain", String(readSensor()));
});
server.on("/relay", HTTP_POST, [](AsyncWebServerRequest *req){
  String state = req->getParam("state", true)->value();
  digitalWrite(RELAY_PIN, state == "on" ? HIGH : LOW);
  req->send(200, "text/plain", "ok");
});
```

**Wolframscript side:**
```mathematica
esp32 = "http://192.168.1.42";

getData[] := ToExpression[URLRead[esp32 <> "/sensor", "Body"]]
setRelay[state_] := URLRead[HTTPRequest[
  esp32 <> "/relay",
  <|"Method" -> "POST", "Body" -> {"state" -> state}|>
]]

(* control loop with PID or signal processing *)
data = Table[
  val = getData[];
  If[val > threshold, setRelay["on"], setRelay["off"]];
  {AbsoluteTime[], val},
  {50}
];

ListLinePlot[data, PlotLabel -> "ESP32 Sensor Log"]
```

---

## Architecture 3: MQTT — Best for Real-Time

```mathematica
Needs["MQTT`"]
client = MQTTConnect["localhost"];

MQTTSubscribe[client, "esp32/sensors", Function[{topic, msg},
  val = ImportString[msg, "JSON"];
  result = RunMachineLearning[val];
  MQTTPublish[client, "esp32/commands", ExportString[result, "JSON"]]
]];
```

---

## Which to use?

| Use case | Architecture |
|----------|-------------|
| Quick prototyping, one ESP32 | Serial |
| LAN control, multiple devices | WiFi/HTTP |
| Real-time streaming, robotics | MQTT |
| Just math on captured data | Run wolframscript offline on saved CSV |
