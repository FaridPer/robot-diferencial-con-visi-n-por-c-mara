#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

const char* ssid     = "XXX";
const char* password = "xxxx";

ESP8266WebServer server(80);

void enviarComando(String cmd) {
  Serial.println(cmd);  // println para que Arduino lea hasta \n
}

void setup() {
  Serial.begin(9600);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(1000);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println(" Conectado!");
  Serial.println(WiFi.localIP());

  server.on("/", []() {
    String html = "";
    html += "<html><head>";
    html += "<meta charset='utf-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
    html += "<title>Control Robot</title>";
    html += "<style>";
    html += "body { font-family: sans-serif; text-align: center; padding: 20px; background: #1a1a2e; color: white; }";
    html += "button { width: 120px; padding: 15px; margin: 8px; font-size: 18px; font-weight: bold; border: none; border-radius: 10px; cursor: pointer; }";
    html += ".fwd  { background: #4CAF50; color: white; }";
    html += ".bwd  { background: #2196F3; color: white; }";
    html += ".stop { background: #f44336; color: white; }";
    html += ".turn { background: #FF9800; color: white; }";
    html += ".goto { background: #9C27B0; color: white; width: 260px; }";
    html += ".rst  { background: #607D8B; color: white; }";
    html += "input { padding: 10px; font-size: 16px; width: 100px; border-radius: 8px; border: none; margin: 5px; }";
    html += ".coords { margin: 20px auto; }";
    html += "</style></head><body>";
    html += "<h2>Control del Robot</h2>";

    // Botones de movimiento
    html += "<div><button class='fwd' onclick=\"fetch('/cmd?v=F')\">Adelante</button></div>";
    html += "<div>";
    html += "<button class='turn' onclick=\"fetch('/cmd?v=L')\">Izquierda</button>";  // L y R intercambiados
    html += "<button class='stop' onclick=\"fetch('/cmd?v=S')\">Stop</button>";
    html += "<button class='turn' onclick=\"fetch('/cmd?v=R')\">Derecha</button>";
    html += "</div>";
    html += "<div><button class='bwd' onclick=\"fetch('/cmd?v=B')\">Atras</button></div>";

    // Reset de posicion
    html += "<div style='margin-top:15px'>";
    html += "<button class='rst' onclick=\"fetch('/cmd?v=X')\">Reset posicion</button>";
    html += "</div>";

    // Navegacion a coordenadas
    html += "<div class='coords' style='margin-top:25px'>";
    html += "<h3>Ir a coordenadas (metros)</h3>";
    html += "X: <input type='number' id='cx' step='0.01' value='0.00'>";
    html += "Y: <input type='number' id='cy' step='0.01' value='0.00'>";
    html += "<br><br>";
    html += "<button class='goto' onclick='enviarCoordenadas()'>Ir a coordenada</button>";
    html += "</div>";

    html += "<script>";
    html += "function enviarCoordenadas() {";
    html += "  var x = document.getElementById('cx').value;";
    html += "  var y = document.getElementById('cy').value;";
    html += "  fetch('/goto?x=' + x + '&y=' + y);";
    html += "}";
    html += "</script>";

    html += "</body></html>";
    server.send(200, "text/html", html);
  });

  // Comandos simples F, B, L, R, S, X
  server.on("/cmd", []() {
    String v = server.arg("v");
    if (v.length() > 0) enviarComando(v);
    server.send(200, "text/plain", "ok");
  });

  // Navegacion a coordenadas
  server.on("/goto", []() {
    String x = server.arg("x");
    String y = server.arg("y");
    if (x.length() > 0 && y.length() > 0) {
      enviarComando("G" + x + "," + y);
    }
    server.send(200, "text/plain", "ok");
  });

  server.begin();
}

void loop() {
  server.handleClient();
}
