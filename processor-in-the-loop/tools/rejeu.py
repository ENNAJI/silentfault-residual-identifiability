#!/usr/bin/env python3
"""Rejeu de traces du jumeau A7 sur un nœud FIT IoT-LAB (à lancer sur le frontal SSH, bibliothèque standard seulement).

Se connecte au port série du nœud (TCP <nœud>:20000), envoie chaque pas d'une trace .a7tr, lit la réponse (cycles, alarme,
résidus normalisés), compare au jumeau Python de référence et écrit un CSV par trace et un résumé JSON.
Usage :
  python3 rejeu.py --noeud st-iotnode-3 info            infos du micrologiciel
  python3 rejeu.py --noeud st-iotnode-3 autotest        autotest embarqué (test unitaire sur cible)
  python3 rejeu.py --noeud st-iotnode-3 rejeu traces/*.a7tr [--max-pas N] [--sortie resultats]
  python3 rejeu.py --noeud st-iotnode-3 attitude traces/*.a1at       loi d'attitude A1 (PID, INDI, INDI-SM)
  python3 rejeu.py --noeud st-iotnode-3 cache                        autotest avec cache et prélecture coupés puis remis
  python3 rejeu.py --noeud m3-5 bench 0:30,2:30,3:30                 bancs d'énergie (mode:secondes), horodatés en UTC
Micrologiciel v2 (pil.c) ; --freq donne l'horloge de la carte pour convertir les cycles en µs.
"""
import argparse, csv, json, math, os, socket, statistics, struct, sys, time

SYNC = b'\xa5\x5a'
FREQ = 80e6


class Noeud:
    def __init__(self, host, port=20000, timeout=10.0, essais=30):
        for k in range(essais):   # le serveur série du nœud refuse la connexion quelques secondes après la précédente
            try:
                self.s = socket.create_connection((host, port), timeout=timeout)
                break
            except ConnectionRefusedError:
                if k == essais - 1:
                    raise
                time.sleep(2.0)
        self.s.settimeout(timeout)
        self.buf = b''

    def send(self, data):
        self.s.sendall(data)

    def read_n(self, n):
        while len(self.buf) < n:
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('connexion fermée par le nœud')
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def read_line(self, prefix=b''):
        while True:
            i = self.buf.find(b'\n')
            if i >= 0:
                line, self.buf = self.buf[:i], self.buf[i + 1:]
                if line.strip() and (not prefix or line.startswith(prefix)):
                    return line.decode(errors='replace').strip()
                continue
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('connexion fermée par le nœud')
            self.buf += chunk

    def drain(self, wait=0.3):
        self.s.settimeout(wait)
        try:
            while self.s.recv(4096):
                pass
        except (socket.timeout, BlockingIOError):
            pass
        self.s.settimeout(10.0)
        self.buf = b''

    def step(self, inputs):
        self.send(SYNC + b'F' + struct.pack('<20f', *inputs))
        return self.recv_step()

    def recv_step(self):
        while True:   # resynchronisation sur l'en-tête de réponse
            b = self.read_n(1)
            if b == b'\x5a' and self.read_n(1) == b'\xa5':
                break
        body = self.read_n(18)
        rec = b'\x5a\xa5' + body
        if sum(rec[:19]) & 0xFF != rec[19]:
            raise ValueError('somme de contrôle incorrecte')
        cyc, alarm = struct.unpack('<IB', body[:5])
        z = struct.unpack('<3f', body[5:17])
        return cyc, alarm, z


def read_trace(path):
    with open(path, 'rb') as f:
        magic, ver, n, de, dt = struct.unpack('<4sIIff', f.read(20))
        assert magic == b'A7TR', path
        data = f.read()
    rows = [struct.unpack_from('<24f', data, 96 * k) for k in range(n)]
    return de, dt, rows


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q / 100 * (len(v) - 1))))]


def rejeu(nd, path, outdir, max_steps):
    de, dt, rows = read_trace(path)
    if max_steps:
        rows = rows[:max_steps]
    nd.drain()
    nd.send(SYNC + b'R' + struct.pack('<2f', de, dt))
    while nd.read_n(1) != b'r':
        pass
    name = os.path.splitext(os.path.basename(path))[0]
    cycles, first_c, first_r, dz = [], None, None, []
    t0 = time.time()
    with open(os.path.join(outdir, name + '_noeud.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['pas', 't', 'cycles', 'alarme', 'z0', 'z1', 'z2', 'z0_ref', 'z1_ref', 'z2_ref', 'alarme_ref'])
        W = 24   # trames envoyées d'avance (le nœud reçoit par interruption dans un tampon de 4 Ko)
        for k in range(min(W, len(rows))):
            nd.send(SYNC + b'F' + struct.pack('<20f', *rows[k][:20]))
        for k, row in enumerate(rows):
            cyc, al, z = nd.recv_step()
            if k + W < len(rows):
                nd.send(SYNC + b'F' + struct.pack('<20f', *rows[k + W][:20]))
            cycles.append(cyc)
            ra = int(row[23])
            if al and first_c is None:
                first_c = (k, al)
            if ra and first_r is None:
                first_r = (k, ra)
            for i in range(3):
                if math.isfinite(z[i]) and math.isfinite(row[20 + i]):
                    dz.append(abs(z[i] - row[20 + i]))
            w.writerow([k, f'{row[0]:.4f}', cyc, al, *(f'{x:.6g}' for x in z), *(f'{x:.6g}' for x in row[20:23]), ra])
    ok = (first_c or (None, 0))[1] == (first_r or (None, 0))[1] and (first_c is None or abs(first_c[0] - first_r[0]) <= 2)
    res = dict(trace=name, pas=len(rows), duree_rejeu_s=round(time.time() - t0, 1),
               cycles_mediane=statistics.median(cycles), cycles_p99=pct(cycles, 99), cycles_max=max(cycles), cycles_min=min(cycles),
               us_mediane=round(statistics.median(cycles) / FREQ * 1e6, 2), us_max=round(max(cycles) / FREQ * 1e6, 2),
               charge_pct_pas_2_5ms=round(100 * max(cycles) / FREQ / 2.5e-3, 2),
               alarme_noeud=first_c, alarme_ref=first_r, dz_max=max(dz) if dz else None, z_compares=len(dz), resultat='OK' if ok else 'ECHEC')
    print(json.dumps(res), flush=True)
    return res


def rejeu_attitude(nd, path, outdir):
    with open(path, 'rb') as f:
        magic, ver, n, law, de = struct.unpack('<4sIIIf', f.read(20))
        data = f.read()
    rows = [struct.unpack_from('<12f', data, 48 * k) for k in range(n)]
    nd.drain()
    nd.send(SYNC + b'a' + struct.pack('<Bf', law, de))
    while nd.read_n(1) != b'a':
        pass
    name = os.path.splitext(os.path.basename(path))[0]
    W, cycles, du = 24, [], 0.0
    for k in range(min(W, n)):
        nd.send(SYNC + b'G' + struct.pack('<9f', *rows[k][:9]))
    for k in range(n):
        while True:
            b = nd.read_n(1)
            if b == b'\x5a' and nd.read_n(1) == b'\xa5':
                break
        body = nd.read_n(17)
        if sum(b'\x5a\xa5' + body[:16]) & 0xFF != body[16]:
            raise ValueError('somme de contrôle incorrecte')
        cyc, = struct.unpack('<I', body[:4])
        u = struct.unpack('<3f', body[4:16])
        cycles.append(cyc)
        du = max(du, max(abs(u[i] - rows[k][9 + i]) for i in range(3)))
        if k + W < n:
            nd.send(SYNC + b'G' + struct.pack('<9f', *rows[k + W][:9]))
    res = dict(trace=name, loi=['PID', 'INDI', 'INDI-SM'][law], pas=n, cycles_mediane=statistics.median(cycles), cycles_p99=pct(cycles, 99),
               cycles_max=max(cycles), us_max=round(max(cycles) / FREQ * 1e6, 2), du_max_rad=du, resultat='OK' if du < 1e-3 else 'ECHEC')
    print(json.dumps(res), flush=True)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--noeud', required=True)
    ap.add_argument('--port', type=int, default=20000)
    ap.add_argument('--sortie', default='resultats')
    ap.add_argument('--max-pas', type=int, default=0)
    ap.add_argument('--freq', type=float, default=80e6)
    ap.add_argument('action', choices=('info', 'autotest', 'rejeu', 'attitude', 'cache', 'bench'))
    ap.add_argument('traces', nargs='*')
    a = ap.parse_args()
    os.makedirs(a.sortie, exist_ok=True)
    global FREQ
    FREQ = a.freq
    nd = Noeud(a.noeud, a.port)
    nd.drain()
    if a.action == 'info':
        nd.send(SYNC + b'I'); line = nd.read_line(b'PIL'); print(line)
        open(os.path.join(a.sortie, 'info.txt'), 'w').write(line + '\n')
    elif a.action == 'autotest':
        nd.send(SYNC + b'T'); line = nd.read_line(b'AUTOTEST'); print(line)
        open(os.path.join(a.sortie, 'autotest.txt'), 'w').write(line + '\n')
        sys.exit(0 if ' PASS ' in line else 1)
    elif a.action == 'cache':
        res = {}
        for label, on in (('cache_on', 1), ('cache_off', 0), ('cache_on_2', 1)):
            nd.send(SYNC + b'K' + bytes([on])); assert nd.read_n(1) == b'k'
            nd.send(SYNC + b'T'); res[label] = nd.read_line(b'AUTOTEST')
            print(label, res[label], flush=True)
        json.dump(res, open(os.path.join(a.sortie, 'cache.json'), 'w'), indent=1)
    elif a.action == 'bench':
        res = []
        for spec in a.traces[0].split(','):
            mode, secs = (int(x) for x in spec.split(':'))
            nd.send(SYNC + b'B' + struct.pack('<BH', mode, secs))
            nd.read_line(b'BENCH START'); t0 = time.time()
            nd.s.settimeout(secs + 30)
            end = nd.read_line(b'BENCH END'); t1 = time.time()
            nd.s.settimeout(10.0)
            r = dict(mode=mode, secondes=secs, debut_utc=t0, fin_utc=t1, ligne=end)
            print(json.dumps(r), flush=True); res.append(r)
            time.sleep(3)
        json.dump(res, open(os.path.join(a.sortie, 'bench.json'), 'w'), indent=1)
    elif a.action == 'attitude':
        out = [rejeu_attitude(nd, p, a.sortie) for p in a.traces]
        json.dump(out, open(os.path.join(a.sortie, 'resume_attitude.json'), 'w'), indent=1)
        sys.exit(0 if all(r['resultat'] == 'OK' for r in out) else 1)
    else:
        out = [rejeu(nd, p, a.sortie, a.max_pas) for p in a.traces]
        json.dump(out, open(os.path.join(a.sortie, 'resume_rejeu.json'), 'w'), indent=1)
        sys.exit(0 if all(r['resultat'] == 'OK' for r in out) else 1)


if __name__ == '__main__':
    main()
