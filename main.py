from machine import Pin, PWM, RTC
import network, socket, time, ubinascii, uhashlib, ntptime, ujson, _thread, errno

# -----------------------------
# Configuración: parámetros usados
# -----------------------------
BRK_IP = "192.168.1.101"    # IP bróker (mantén igual)
BRK_PORT = 5051
WIFI_SSID = "Ejemplo"
WIFI_PASS = "12345678"

# Pines (igual a tu versión)
PIN_IN1 = 16
PIN_IN2 = 17
PIN_IN3 = 18
PIN_IN4 = 19
PIN_ENA = 20
PIN_ENB = 21
PIN_SERVO_GIRO = 22
PIN_SERVO_EXT = 26
PIN_SERVO_ALT = 27

# PWM / constantes
PWM_FREQ_MOTOR = 1000
PWM_FREQ_SERVO = 50
DUTY_NEUTRO = 0
VEL_BASE_A = 90000
VEL_BASE_B = 30000

# Estado compartido
broker_sock = None
broker_lock = _thread.allocate_lock()
sequences = {}            # nombre -> secuencia dict
scheduled_tasks = []      # lista de dicts: {'name':..., 'time':(h,m,s)}

# -----------------------------
# Hardware setup
# -----------------------------
# Pines puente-H
_in1 = Pin(PIN_IN1, Pin.OUT)
_in2 = Pin(PIN_IN2, Pin.OUT)
_in3 = Pin(PIN_IN3, Pin.OUT)
_in4 = Pin(PIN_IN4, Pin.OUT)
# PWMs
_ena = PWM(Pin(PIN_ENA))
_enb = PWM(Pin(PIN_ENB))
_ena.freq(PWM_FREQ_MOTOR)
_enb.freq(PWM_FREQ_MOTOR)
# Servos
_srv_giro = PWM(Pin(PIN_SERVO_GIRO)); _srv_giro.freq(PWM_FREQ_SERVO)
_srv_ext = PWM(Pin(PIN_SERVO_EXT)); _srv_ext.freq(PWM_FREQ_SERVO)
_srv_alt = PWM(Pin(PIN_SERVO_ALT)); _srv_alt.freq(PWM_FREQ_SERVO)
# Led onboard
_led = Pin("LED", Pin.OUT)

# -----------------------------
# Utilidades internas
# -----------------------------
def clamp(x, a, b):
    return a if x < a else (b if x > b else x)

# -----------------------------
# Movimiento - API simple
# -----------------------------
def stop_all():
    """Detiene motores y apaga LED."""
    _in1.value(0); _in2.value(0)
    _in3.value(0); _in4.value(0)
    _ena.duty_u16(0); _enb.duty_u16(0)
    _led.value(0)
    print("[STOP] Parado")

def set_speed(v_cm_s, w_deg_s):
    """Convierto v,w a señales PWM para cada motor.
    v: velocidad lineal (cm/s), w: rotación (grados/s)
    """
    # factores calibrados (mismos que antes, solo renombrados)
    F_V = 6500
    F_W = 500
    left = int(v_cm_s * F_V + w_deg_s * F_W)
    right = int(v_cm_s * F_V - w_deg_s * F_W)
    left = clamp(left, -65535, 65535)
    right = clamp(right, -65535, 65535)

    # Aplico a motor A (izq)
    if left > 0:
        _in1.value(1); _in2.value(0); _ena.duty_u16(abs(left))
    elif left < 0:
        _in1.value(0); _in2.value(1); _ena.duty_u16(abs(left))
    else:
        _in1.value(0); _in2.value(0); _ena.duty_u16(0)

    # Motor B (der)
    if right > 0:
        _in3.value(1); _in4.value(0); _enb.duty_u16(abs(right))
    elif right < 0:
        _in3.value(0); _in4.value(1); _enb.duty_u16(abs(right))
    else:
        _in3.value(0); _in4.value(0); _enb.duty_u16(0)

    _led.value(1 if (left != 0 or right != 0) else 0)
    print(f"[MOVE] v={v_cm_s}, w={w_deg_s} -> L={left}, R={right}")

# Movimientos clásicos
def forward():
    _in1.value(1); _in2.value(0)
    _in3.value(1); _in4.value(0)
    _ena.duty_u16(VEL_BASE_A); _enb.duty_u16(VEL_BASE_B)
    _led.value(1)
    print("[CMD] Adelante")

def back():
    _in1.value(0); _in2.value(1)
    _in3.value(0); _in4.value(1)
    _ena.duty_u16(VEL_BASE_A); _enb.duty_u16(VEL_BASE_B)
    _led.value(1)
    print("[CMD] Atrás")

def turn_left():
    _in1.value(0); _in2.value(1)
    _in3.value(1); _in4.value(0)
    _ena.duty_u16(VEL_BASE_A); _enb.duty_u16(VEL_BASE_B)
    _led.value(1)
    print("[CMD] Izquierda")

def turn_right():
    _in1.value(1); _in2.value(0)
    _in3.value(0); _in4.value(1)
    _ena.duty_u16(VEL_BASE_A); _enb.duty_u16(VEL_BASE_B)
    _led.value(1)
    print("[CMD] Derecha")

# -----------------------------
# Servos
# -----------------------------
def _servo_write(pwm_obj, deg):
    MIN = 1000
    MAX = 8000
    deg = clamp(deg, 0, 180)
    duty = int(MIN + (deg/180.0) * (MAX - MIN))
    pwm_obj.duty_u16(duty)
    print(f"[SERVO] {deg}°")

def set_giro(deg): _servo_write(_srv_giro, deg)
def set_ext(deg): _servo_write(_srv_ext, deg)
def set_alt(deg): _servo_write(_srv_alt, deg)

# -----------------------------
# Ejecución de estados / secuencias
# -----------------------------

def process_state(st):
    """st es dict con posibles claves: v,w,alfa0,alfa1,alfa2,duration"""
    try:
        v = st.get('v', 0); w = st.get('w', 0)
        a0 = st.get('alfa0', None); a1 = st.get('alfa1', None); a2 = st.get('alfa2', None)
        t = st.get('duration', 0)
        print(f"[STATE] v={v}, w={w}, a0={a0}, a1={a1}, a2={a2}, t={t}")
        set_speed(v, w)
        if a0 is not None: set_giro(a0)
        if a1 is not None: set_ext(a1)
        if a2 is not None: set_alt(a2)
        if t and t > 0:
            time.sleep(t)
            stop_all()
    except Exception as e:
        print("[ERR] process_state:", e)


def execute_sequence(seq):
    if not isinstance(seq, dict) or 'states' not in seq:
        print('[ERR] Secuencia no válida')
        return
    name = seq.get('name', 'sin_nombre')
    print(f"[SEQ] Iniciando '{name}' ({len(seq['states'])} pasos)")
    for i, s in enumerate(seq['states']):
        print(f"  Paso {i+1}/{len(seq['states'])}")
        process_state(s)
        time.sleep(0.1)
    stop_all()
    print(f"[SEQ] Terminado '{name}'")

# -----------------------------
# WiFi + NTP (único bloque)
# -----------------------------

def wifi_connect(ssid=WIFI_SSID, pwd=WIFI_PASS, timeout=10):
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        wlan.connect(ssid, pwd)
        print('[WIFI] Conectando...')
        t0 = time.time()
        while not wlan.isconnected() and (time.time() - t0) < timeout:
            time.sleep(0.5)
    if wlan.isconnected():
        print('[WIFI] OK - IP:', wlan.ifconfig()[0])
        return wlan
    else:
        raise OSError('No se pudo conectar WiFi')


def sync_time_colombia():
    try:
        ntptime.host = 'pool.ntp.org'
        ntptime.settime()
        # Ajuste UTC-5
        UTC_OFFSET = -5 * 3600
        now = time.time() + UTC_OFFSET
        tm = time.localtime(now)
        RTC().datetime((tm[0], tm[1], tm[2], tm[6], tm[3], tm[4], tm[5], 0))
        print('[NTP] Hora sincronizada:', tm[3], ':', tm[4], ':', tm[5])
    except Exception as e:
        print('[NTP] Falló:', e)

# -----------------------------
# Web (HTTP + WebSocket simple)
# Página HTML — estilo distinto, título "Control"
# -----------------------------
HTML = """<!doctype html>
<html lang='es'>
<head>
<meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Control</title>
<style>
body{font-family:system-ui,Segoe UI,Arial;background:#f4f6f8;color:#0f1724;margin:0;padding:20px}
.box{max-width:460px;margin:0 auto;background:#ffffff;border-radius:12px;padding:18px;box-shadow:0 8px 24px rgba(15,23,36,0.08)}
h1{margin:0 0 12px;font-size:20px;color:#0f1724}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin-top:12px}
.btn{padding:12px;border-radius:8px;border:0;background:#0f1724;color:#fff;font-size:16px;cursor:pointer}
.btn.stop{background:#c2262a}
.input{width:100%;padding:10px;border-radius:8px;border:1px solid #e6eef6;margin-top:12px}
</style>
</head>
<body>
<div class='box'>
<h1>Control</h1>
<div class='grid'>
<div></div><button class='btn' onclick="send('adelante')">⬆️</button><div></div>
<button class='btn' onclick="send('izquierda')">⬅️</button>
<button class='btn stop' onclick="send('parar')">⏹</button>
<button class='btn' onclick="send('derecha')">➡️</button>
<div></div><button class='btn' onclick="send('atras')">⬇️</button><div></div>
</div>
<input id='topic' class='input' placeholder='Tópico' value='UDFJC/emb1/robot4/RPi/state'>
<button class='btn' style='width:100%;margin-top:10px' onclick='subscribe()'>Suscribir</button>
</div>
<script>
let ws = new WebSocket('ws://'+location.host+'/');
function send(cmd){ if(ws.readyState===1) ws.send(cmd); else alert('Conexión WebSocket inactiva'); }
function subscribe(){ let t=document.getElementById('topic').value.trim(); if(t) ws.send('subscribe_'+t); else alert('Escribe tópico'); }
</script>
</body>
</html>
"""

# -----------------------------
# WebSocket helpers (handshake + frame recv)
# -----------------------------

def ws_handshake(client, req_bytes):
    try:
        key = None
        for line in req_bytes.split(b"\r\n"):
            if line.startswith(b"Sec-WebSocket-Key:"):
                key = line.split(b":",1)[1].strip()
                break
        if not key:
            return False
        magic = key + b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
        accept = ubinascii.b2a_base64(uhashlib.sha1(magic).digest()).decode().strip()
        client.send(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: "+accept.encode()+b"\r\n\r\n")
        return True
    except Exception as e:
        print('[WS] handshake err', e)
        return False


def ws_recv_frame(client):
    try:
        hdr = client.recv(2)
        if not hdr or len(hdr) < 2:
            return None
        length = hdr[1] & 0x7F
        mask = client.recv(4)
        data = bytearray(client.recv(length))
        for i in range(length):
            data[i] ^= mask[i % 4]
        return data.decode()
    except Exception:
        return None

# -----------------------------
# Broker client (hilo)
# -----------------------------

def send_sub(topic):
    global broker_sock
    with broker_lock:
        if not broker_sock:
            print('[BRK] socket no disponible')
            return
        pkt = {'action':'SUB','topic':topic}
        try:
            broker_sock.send((ujson.dumps(pkt)+'\n').encode())
            print('[BRK] Suscripción enviada:', topic)
        except Exception as e:
            print('[BRK] send_sub error', e)
            try:
                broker_sock.close()
            except: pass
            broker_sock = None


def broker_thread():
    global broker_sock, sequences, scheduled_tasks
    buf = b''
    while True:
        # revisar tareas programadas
        now = time.localtime()
        hms = (now[3], now[4], now[5])
        to_exec = [t for t in scheduled_tasks if hms >= t['time']]
        for t in to_exec:
            print('[TASK] Ejecutando', t['name'])
            if t['name'] in sequences:
                execute_sequence(sequences[t['name']])
            else:
                print('[TASK] secuencia no encontrada', t['name'])
            try: scheduled_tasks.remove(t)
            except: pass

        # (re)conectar si hace falta
        if not broker_sock:
            try:
                addr = socket.getaddrinfo(BRK_IP, BRK_PORT)[0][-1]
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(1.0)
                s.connect(addr)
                with broker_lock:
                    broker_sock = s
                print('[BRK] Conectado al bróker')
            except Exception as e:
                broker_sock = None
                print('[BRK] no conectado:', e)
                time.sleep(5)
                continue

        # leer mensajes
        try:
            broker_sock.settimeout(0.1)
            data = broker_sock.recv(1024)
            if not data:
                print('[BRK] bróker cerró')
                with broker_lock:
                    try: broker_sock.close()
                    except: pass
                    broker_sock = None
                continue
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n',1)
                if not line: continue
                try:
                    msg = ujson.loads(line.decode())
                    print('[BRK] <-', msg)
                    if isinstance(msg.get('data'), dict):
                        d = msg['data']
                        act = d.get('action')
                        if act == 'create':
                            seq = d.get('sequence', {}); name = seq.get('name')
                            if name:
                                sequences[name] = seq
                                print('[BRK] Secuencia guardada', name)
                        elif act in ('execute','execute_now'):
                            name = d.get('name')
                            if name in sequences: execute_sequence(sequences[name])
                            else: print('[BRK] secuencia no encontrada', name)
                        elif act == 'schedule_at':
                            name = d.get('name'); tstr = d.get('time')
                            if name and tstr:
                                try:
                                    p = tstr.split(':'); hh=int(p[0]); mm=int(p[1]); ss=int(p[2])
                                    scheduled_tasks.append({'name':name,'time':(hh,mm,ss)})
                                    print('[BRK] Programada', name, tstr)
                                except Exception:
                                    print('[BRK] formato hora inválido')
                        elif act is None and any(k in d for k in ('v','w','alfa0','alfa1','alfa2')):
                            process_state(d)
                        else:
                            print('[BRK] acción desconocida')
                    else:
                        print('[BRK] mensaje informativo')
                except Exception as e:
                    print('[BRK] json err', e)
        except OSError as e:
            if e.args and e.args[0] == errno.ETIMEDOUT:
                pass
            else:
                print('[BRK] OSError', e)
                with broker_lock:
                    try: broker_sock.close()
                    except: pass
                    broker_sock = None
        except Exception as e:
            print('[BRK] unexpected', e)
            with broker_lock:
                try: broker_sock.close()
                except: pass
                broker_sock = None
        time.sleep(0.5)

# -----------------------------
# Servidor HTTP + WebSocket principal
# -----------------------------

def main_server():
    addr = socket.getaddrinfo('0.0.0.0', 80)[0][-1]
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(addr); srv.listen(1)
    print('[HTTP] Servidor en', network.WLAN(network.STA_IF).ifconfig()[0])

    while True:
        try:
            cl, remote = srv.accept()
            req = cl.recv(1024)
            if b'Upgrade: websocket' in req:
                if ws_handshake(cl, req):
                    while True:
                        msg = ws_recv_frame(cl)
                        if msg is None: break
                        print('[WS] cmd', msg)
                        if msg == 'adelante': forward()
                        elif msg == 'atras': back()
                        elif msg == 'izquierda': turn_left()
                        elif msg == 'derecha': turn_right()
                        elif msg == 'parar': stop_all()
                        elif msg.startswith('subscribe_'):
                            topic = msg.split('_',1)[1]
                            send_sub(topic)
            else:
                cl.send(b'HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n')
                cl.send(HTML.encode())
            cl.close()
        except Exception as e:
            print('[HTTP] err', e)

# -----------------------------
# Inicio del programa
# -----------------------------

if __name__ == '__main__':
    try:
        wlan = wifi_connect()
    except Exception as e:
        print('Fallo WiFi:', e)
    try:
        sync_time_colombia()
    except Exception:
        pass

    # Estado inicial
    stop_all()

    # Iniciar hilo del bróker
    _thread.start_new_thread(broker_thread, ())

    # Iniciar servidor principal (blocking)
    main_server()
