#!/usr/bin/env python3
# Copyright 2026 Rafael Carbonell Lázaro
# SPDX-License-Identifier: CC-BY-4.0
"""
Test guiado y estandarizado de la máquina de estados del PLC (firmware jerárquico).

Uso (con el launch del PLC ya corriendo en otra terminal):

    ros2 run caddy_ai2_ros2_plc_schneider_tm241ce40t plc_sequence_test.py --ip 10.10.10.2

Para cada paso imprime qué tiene que hacer el operador, espera Enter, aplica la
acción del script (si la hay: control_request por el GpioCommandController) y
comprueba el estado leído hasta que se cumple o vence el timeout.

- Pasos 1-9: leen /plc_schneider_gpio_controller/gpio_states (ROS 2).
- Pasos 10-13: ros2_control_node ya está muerto (prueba de pérdida de
  heartbeat), así que leen los registros 0-12 directamente por Modbus TCP
  (FC03, sin dependencias externas).

Prueba de heartbeat: se mata ros2_control_node con SIGKILL a propósito. Con
Ctrl+C el hardware interface ejecuta on_deactivate, que escribe
control_request=0: el PLC sale por POST -> AUTO_PRE de forma ordenada y NO se
prueba la pérdida de heartbeat.

Teclas en cada paso: Enter = ejecutar, s = saltar, q = salir.
Al final imprime un resumen y guarda un CSV en ~/.ros/.

Solo para banco: coche parado, ruedas en alto o sin tracción, seta a mano.
"""

import argparse
import csv
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

# --- Códigos de estado (MW_PLC_State, firmware jerárquico) -------------------
ST0_PLC_ERROR = 0
ST1_MARCHA_OFF = 10
ST2_MANUAL_PRE = 120
ST2_MANUAL_MARCHA = 220
ST2_MANUAL_POST = 320
ST2_MANUAL_ALARMA = 420
ST2_AUTO_PRE = 130
ST2_AUTO_MARCHA = 230
ST2_AUTO_POST = 330
ST2_AUTO_ALARMA = 430

STATE_NAMES = {
    ST0_PLC_ERROR: 'ST0_PLC_ERROR',
    1: 'ST0_PLC_MARCHA',
    ST1_MARCHA_OFF: 'ST1_MARCHA_OFF',
    ST2_MANUAL_PRE: 'ST2_MANUAL_PRE',
    ST2_MANUAL_MARCHA: 'ST2_MANUAL_MARCHA',
    ST2_MANUAL_POST: 'ST2_MANUAL_POST',
    ST2_MANUAL_ALARMA: 'ST2_MANUAL_ALARMA',
    ST2_AUTO_PRE: 'ST2_AUTO_PRE',
    ST2_AUTO_MARCHA: 'ST2_AUTO_MARCHA',
    ST2_AUTO_POST: 'ST2_AUTO_POST',
    ST2_AUTO_ALARMA: 'ST2_AUTO_ALARMA',
}

# Registros GVL_MODBUS (0-based, holding)
REG_PC_HEARTBEAT = 0
REG_PLC_HEARTBEAT = 9
REG_PLC_STATE = 10
REG_PLC_INTERLOCK = 11
REG_PLC_ESTOP = 12

# Firmware: FB_HeartbeatWatchdog 1000 ms + T_Post_Min 500 ms. Margen para el
# ciclo MAST (20 ms), el polling y la detección del último heartbeat.
HB_INTERLOCK_MAX_S = 1.5
HB_ALARMA_MAX_S = 2.3


def state_name(code):
    if code is None:
        return '-'
    return STATE_NAMES.get(int(code), str(int(code)))


# --- Modbus TCP mínimo (FC03) -----------------------------------------------
def modbus_read_holding(sock, unit, address, count, transaction_id=1):
    """Lee `count` holding registers desde `address` (FC03). Devuelve lista de uint16."""
    pdu = struct.pack('>BHH', 0x03, address, count)
    mbap = struct.pack('>HHHB', transaction_id & 0xFFFF, 0, len(pdu) + 1, unit)
    sock.sendall(mbap + pdu)
    header = _recv_exact(sock, 7)
    _, _, length, _ = struct.unpack('>HHHB', header)
    body = _recv_exact(sock, length - 1)
    function = body[0]
    if function & 0x80:
        raise IOError(f'Excepción Modbus {body[1]} en FC03')
    byte_count = body[1]
    data = body[2:2 + byte_count]
    return list(struct.unpack('>' + 'H' * (byte_count // 2), data))


def _recv_exact(sock, n):
    buf = b''
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise IOError('Conexión Modbus cerrada por el PLC')
        buf += chunk
    return buf


def to_int16(value):
    return value - 0x10000 if value >= 0x8000 else value


class ModbusSource:
    """Lee el PLC directamente por Modbus TCP (no depende de ros2_control)."""

    def __init__(self, ip, port=502, unit=255, timeout=1.0):
        self.ip, self.port, self.unit, self.timeout = ip, port, unit, timeout
        self._sock = None
        self._tid = 0

    def _connect(self):
        self._sock = socket.create_connection((self.ip, self.port), timeout=self.timeout)

    def read(self):
        """Devuelve dict con state/interlock/estop/plc_heartbeat/pc_heartbeat, o None."""
        try:
            if self._sock is None:
                self._connect()
            self._tid += 1
            regs = modbus_read_holding(self._sock, self.unit, 0, 13, self._tid)
        except (OSError, IOError):
            self.close()
            return None
        return {
            'state': to_int16(regs[REG_PLC_STATE]),
            'interlock': regs[REG_PLC_INTERLOCK],
            'estop': regs[REG_PLC_ESTOP],
            'plc_heartbeat': regs[REG_PLC_HEARTBEAT],
            'pc_heartbeat': regs[REG_PC_HEARTBEAT],
        }

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None


class RosSource:
    """Lee gpio_states y publica control_request/velocity en el GpioCommandController."""

    def __init__(self, controller):
        import rclpy
        from rclpy.node import Node
        from control_msgs.msg import DynamicInterfaceGroupValues
        from control_msgs.msg import InterfaceValue

        self._rclpy = rclpy
        self._msg_type = DynamicInterfaceGroupValues
        self._iv_type = InterfaceValue
        rclpy.init()
        self.node = Node('plc_sequence_test')
        self._lock = threading.Lock()
        self._snapshot = None
        self._stamp = 0.0
        self.control_request = 0.0
        self.node.create_subscription(
            DynamicInterfaceGroupValues, f'/{controller}/gpio_states', self._on_state, 10)
        self._pub = self.node.create_publisher(
            DynamicInterfaceGroupValues, f'/{controller}/commands', 10)
        self.node.create_timer(0.1, self._publish)
        self._thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self._thread.start()

    def _on_state(self, msg):
        for group, iv in zip(msg.interface_groups, msg.interface_values):
            if group != 'plc_io':
                continue
            values = dict(zip(iv.interface_names, iv.values))
            snap = {
                'state': int(values.get('plc_state', -999)),
                'interlock': int(values.get('interlock', 0)),
                'estop': int(values.get('estop_active', 0)),
                'plc_heartbeat': int(values.get('plc_heartbeat', 0)),
                'pc_heartbeat': None,
            }
            with self._lock:
                self._snapshot, self._stamp = snap, time.monotonic()

    def _publish(self):
        msg = self._msg_type()
        msg.interface_groups = ['plc_io']
        iv = self._iv_type()
        iv.interface_names = ['control_request', 'velocity']
        iv.values = [float(self.control_request), 0.0]
        msg.interface_values = [iv]
        self._pub.publish(msg)

    def read(self):
        with self._lock:
            if self._snapshot is None or time.monotonic() - self._stamp > 1.0:
                return None  # sin datos recientes
            return dict(self._snapshot)

    def close(self):
        try:
            self.control_request = 0.0
            self._publish()
            time.sleep(0.2)
            self.node.destroy_node()
            self._rclpy.shutdown()
        except Exception:  # noqa: BLE001 - cierre best-effort
            pass


# --- Definición de pasos -----------------------------------------------------
class Step:
    def __init__(self, sid, instruction, check, timeout, source='ros',
                 control_request=None, hold=0.0, must_see=(), forbid=(), special=None):
        self.sid = sid
        self.instruction = instruction
        self.check = check            # snap -> bool
        self.timeout = timeout
        self.source = source          # 'ros' | 'modbus'
        self.control_request = control_request
        self.hold = hold              # s que la condición debe mantenerse
        self.must_see = tuple(must_see)  # estados que deben aparecer por el camino
        self.forbid = tuple(forbid)      # estados que no deben aparecer nunca
        self.special = special


def _st(*codes):
    return lambda s: s['state'] in codes


def build_steps():
    return [
        Step(1, 'Llave FUERA, selector en MANUAL, seta sin pulsar.',
             lambda s: s['state'] == ST1_MARCHA_OFF and s['estop'] == 0, 5,
             special='heartbeat_alive'),
        Step(2, 'Pon el selector en AUTO y mete la llave. Debe quedarse en OFF con amarillo.',
             _st(ST1_MARCHA_OFF), 5, hold=2.0, forbid=(ST2_AUTO_PRE, ST2_MANUAL_PRE)),
        Step(3, 'Baja el selector a MANUAL.',
             _st(ST2_MANUAL_PRE), 5),
        Step(4, 'Suelta freno de mano y acelerador, sin Fwd/Rev (0,5 s en reposo).',
             lambda s: s['state'] == ST2_MANUAL_MARCHA and s['interlock'] == 1, 5),
        Step(5, 'Tira del freno de mano.',
             lambda s: s['state'] == ST2_MANUAL_PRE and s['interlock'] == 0, 3),
        Step(6, 'Suelta el freno de mano y pon el selector en AUTO.',
             lambda s: s['state'] == ST2_AUTO_PRE and s['interlock'] == 0, 8),
        Step(7, 'Freno de mano suelto, sin acelerador. Enter = el script pide control.',
             lambda s: s['state'] == ST2_AUTO_MARCHA and s['interlock'] == 1, 3,
             control_request=1.0),
        Step(8, 'Enter = el script retira control_request (salida ordenada por POST).',
             lambda s: s['state'] == ST2_AUTO_PRE and s['interlock'] == 0, 3,
             control_request=0.0, must_see=(ST2_AUTO_POST,)),
        Step(9, 'Enter = el script vuelve a pedir control.',
             lambda s: s['state'] == ST2_AUTO_MARCHA and s['interlock'] == 1, 3,
             control_request=1.0),
        Step(10, 'Enter = el script mata ros2_control_node con SIGKILL (pérdida de heartbeat).',
             None, 6, source='modbus', special='heartbeat_loss'),
        Step(11, 'Baja el selector a MANUAL.',
             # Con el freno de mano suelto pasa a MANUAL_MARCHA en 0,5 s: ambos valen.
             _st(ST2_MANUAL_PRE, ST2_MANUAL_MARCHA), 5, source='modbus'),
        Step(12, 'Pulsa la seta.',
             lambda s: s['state'] == ST0_PLC_ERROR and s['estop'] == 1
             and s['interlock'] == 0, 5, source='modbus'),
        Step(13, 'Suelta la seta.',
             lambda s: s['state'] in (ST1_MARCHA_OFF, ST2_MANUAL_PRE, ST2_MANUAL_MARCHA)
             and s['estop'] == 0,
             8, source='modbus'),
    ]


# --- Ejecución ---------------------------------------------------------------
class Result:
    def __init__(self, sid, outcome, elapsed, seen, detail=''):
        self.sid, self.outcome, self.elapsed, self.seen, self.detail = (
            sid, outcome, elapsed, seen, detail)


def kill_ros2_control_node():
    """SIGKILL a ros2_control_node: sin on_deactivate, el heartbeat se congela."""
    out = subprocess.run(['pgrep', '-f', 'ros2_control_node'], capture_output=True, text=True)
    pids = [int(p) for p in out.stdout.split() if int(p) != os.getpid()]
    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    return pids


def wait_condition(step, read, period=0.05, clock=time.monotonic, sleep=time.sleep):
    """Espera a que step.check se cumpla (y se mantenga step.hold s). Devuelve Result."""
    t0 = clock()
    seen = []
    ok_since = None
    while True:
        now = clock()
        snap = read()
        if snap is not None:
            if not seen or seen[-1] != snap['state']:
                seen.append(snap['state'])
            if any(s in step.forbid for s in seen):
                return Result(step.sid, 'FAIL', now - t0, seen,
                              f'apareció estado prohibido {state_name(seen[-1])}')
            if step.check(snap):
                ok_since = now if ok_since is None else ok_since
                if now - ok_since >= step.hold:
                    missing = [m for m in step.must_see if m not in seen]
                    if missing:
                        return Result(step.sid, 'FAIL', now - t0, seen,
                                      'no pasó por ' + ', '.join(state_name(m) for m in missing))
                    return Result(step.sid, 'PASS', now - t0, seen)
            else:
                if ok_since is not None and step.hold > 0:
                    return Result(step.sid, 'FAIL', now - t0, seen,
                                  'la condición no se mantuvo')
                ok_since = None
        if now - t0 > step.timeout + step.hold:
            last = snap if snap is not None else {}
            return Result(step.sid, 'FAIL', now - t0, seen,
                          f'timeout; último: estado={state_name(last.get("state"))} '
                          f'interlock={last.get("interlock")} estop={last.get("estop")}'
                          if snap is not None else 'timeout sin datos')
        sleep(period)


def check_heartbeat_alive(step, read, clock=time.monotonic, sleep=time.sleep):
    res = wait_condition(step, read, clock=clock, sleep=sleep)
    if res.outcome != 'PASS':
        return res
    first = read()
    sleep(0.5)
    second = read()
    if first is None or second is None or first['plc_heartbeat'] == second['plc_heartbeat']:
        res.outcome, res.detail = 'FAIL', 'plc_heartbeat no cambia (¿PLC en STOP?)'
    return res


def check_heartbeat_loss(step, read, kill, clock=time.monotonic, sleep=time.sleep):
    """Mata el nodo y mide, desde el último heartbeat del PC, cuándo cae el Interlock y
    cuándo se llega a ST2_AUTO_ALARMA."""
    before = read()
    if before is None or before['state'] != ST2_AUTO_MARCHA:
        return Result(step.sid, 'FAIL', 0.0, [],
                      f'el PLC no está en ST2_AUTO_MARCHA (estado={state_name(before and before["state"])})')
    pids = kill()
    if not pids:
        return Result(step.sid, 'FAIL', 0.0, [], 'no se encontró ros2_control_node')
    t_kill = clock()
    last_hb, t_last_hb = before['pc_heartbeat'], t_kill
    t_interlock = t_alarma = None
    seen = [before['state']]
    while clock() - t_kill < step.timeout:
        snap = read()
        now = clock()
        if snap is not None:
            if snap['pc_heartbeat'] != last_hb:
                last_hb, t_last_hb = snap['pc_heartbeat'], now
            if seen[-1] != snap['state']:
                seen.append(snap['state'])
            if t_interlock is None and snap['interlock'] == 0:
                t_interlock = now
            if t_alarma is None and snap['state'] == ST2_AUTO_ALARMA:
                t_alarma = now
            if t_interlock is not None and t_alarma is not None:
                break
        sleep(0.02)
    if t_interlock is None or t_alarma is None:
        return Result(step.sid, 'FAIL', clock() - t_kill, seen,
                      'no cayó el Interlock' if t_interlock is None else 'no llegó a ST2_AUTO_ALARMA')
    dt_i, dt_a = t_interlock - t_last_hb, t_alarma - t_last_hb
    detail = f'Interlock a 0 en {dt_i:.2f} s, ALARMA en {dt_a:.2f} s (desde el último heartbeat)'
    ok = dt_i <= HB_INTERLOCK_MAX_S and dt_a <= HB_ALARMA_MAX_S
    if ST2_AUTO_POST not in seen:
        detail += '; no se vio ST2_AUTO_POST'
    return Result(step.sid, 'PASS' if ok else 'FAIL', dt_a, seen, detail)


def run(steps, sources, kill=kill_ros2_control_node, ask=input, out=print, start=1):
    results = []
    for step in steps:
        if step.sid < start:
            continue
        out(f'\n[{step.sid}/{len(steps)}] {step.instruction}')
        answer = ask('    Enter = comprobar, s = saltar, q = salir > ').strip().lower()
        if answer == 'q':
            break
        if answer == 's':
            results.append(Result(step.sid, 'SKIP', 0.0, []))
            out('    SKIP')
            continue
        source = sources[step.source]
        if step.control_request is not None and hasattr(source, 'control_request'):
            source.control_request = step.control_request
        if step.special == 'heartbeat_alive':
            res = check_heartbeat_alive(step, source.read)
        elif step.special == 'heartbeat_loss':
            res = check_heartbeat_loss(step, source.read, kill)
        else:
            res = wait_condition(step, source.read)
        results.append(res)
        path = ' -> '.join(state_name(s) for s in res.seen)
        out(f'    {res.outcome} ({res.elapsed:.2f} s) {path} {res.detail}')
    return results


def save_csv(results, directory):
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, time.strftime('plc_sequence_test_%Y%m%d_%H%M%S.csv'))
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['paso', 'resultado', 'tiempo_s', 'estados', 'detalle'])
        for r in results:
            w.writerow([r.sid, r.outcome, f'{r.elapsed:.3f}',
                        ' -> '.join(state_name(s) for s in r.seen), r.detail])
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--ip', default='10.10.10.2', help='IP del PLC (Modbus TCP)')
    parser.add_argument('--port', type=int, default=502)
    parser.add_argument('--unit', type=int, default=255, help='Unit ID (servidor embebido = 255)')
    parser.add_argument('--controller', default='plc_schneider_gpio_controller')
    parser.add_argument('--start', type=int, default=1, help='Empezar en el paso N')
    parser.add_argument('--log-dir', default=os.path.expanduser('~/.ros'))
    args, _ = parser.parse_known_args(argv)  # ignora --ros-args

    print('Test de secuencia PLC. SOLO EN BANCO: coche parado, ruedas en alto, seta a mano.')
    modbus = ModbusSource(args.ip, args.port, args.unit)
    ros = RosSource(args.controller)
    try:
        results = run(build_steps(), {'ros': ros, 'modbus': modbus}, start=args.start)
    except KeyboardInterrupt:
        results = []
        print('\nInterrumpido.')
    finally:
        ros.close()
        modbus.close()

    if results:
        print('\nResumen:')
        for r in results:
            print(f'  paso {r.sid:2d}: {r.outcome:4s} {r.detail}')
        print(f'CSV: {save_csv(results, args.log_dir)}')
    failed = any(r.outcome == 'FAIL' for r in results)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
