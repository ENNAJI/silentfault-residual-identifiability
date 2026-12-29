"""Modèles temporels des deux architectures (simulation à événements discrets, cycle par cycle).

Toutes les durées sont des HYPOTHÈSES de modélisation (ordre de grandeur pour un Cortex-M7 à 480 MHz
et un Cortex-M4 à 168 MHz) ; elles doivent être recalibrées par mesure sur cartes STM32 (banc HIL réel).
Les valeurs sont regroupées dans PARAMS pour être citées dans le manuscrit (tableau des hypothèses).
"""
import math
import numpy as np

T = 2.5e-3  # période de la boucle d'attitude (400 Hz)

PARAMS = dict(
    # référence monoprocesseur (boucle rapide puis tâches coopératives dans le temps restant)
    ref_ekf=230e-6, ref_gps_fusion=180e-6, ref_baro_fusion=60e-6, ref_mag_fusion=90e-6,
    ctrl_pid=30e-6, ctrl_indi=45e-6, out=15e-6, exec_sigma=0.05,
    hp_thread_rate=1000.0, hp_thread_cost=25e-6,          # fil de priorité supérieure (timer/SPI)
    kappa_mem=0.15, tel_sat=64000.0,                      # ralentissement par contention mémoire/DMA
    gcs_byte=0.8e-6, gcs_msg_overhead=5e-6, gcs_budget=300e-6, msg_min=30, msg_max=280,
    tasks=[  # (diviseur de fréquence, budget, durée moyenne, sigma lognormal)
        (8, 150e-6, 110e-6, 0.3),   # navigation, TECS, L1 (50 Hz)
        (1, 60e-6, 40e-6, 0.3),     # journalisation
        (4, 160e-6, 120e-6, 0.4),   # capteurs lents (baro, compas, GNSS, Pitot)
        (8, 90e-6, 60e-6, 0.3),     # batterie, radiocommande, divers
    ],
    # SMART-FW, agent A1 dédié (Cortex-M7)
    a1_io=25e-6, a1_backup=10e-6, a1_hb=8e-6, a1_sigma=0.03,
    a1_isr_rate=300.0, a1_isr_cost=2e-6, a1_timer_rate=1000.0, a1_timer_cost=3e-6,
    # SMART-FW, agent A3 (Cortex-M4) et bus CAN FD
    a3_ekf=700e-6, a3_gps=500e-6, a3_period=5e-3, a1_slot_offset=1.6e-3,
    can_nom=1e6, can_data=5e6, att_bytes=32, tel_frame_bytes=64,
    part_switch=10e-6,  # changement de contexte de partition (hyperviseur)
)


# Matériel. Valeurs de PARAMS ci-dessus : référence et A1 sur Cortex-M7 à 480 MHz (STM32H743, 1027 DMIPS),
# A3 sur Cortex-M4 à 168 MHz (STM32F407, 210 DMIPS). À partir de V7, les trois architectures utilisent le
# STM32H523 (Cortex-M33 à 250 MHz, FPU, FDCAN ; 375 DMIPS, Dhrystone 2.1, ST) : temps d'exécution mis à
# l'échelle par le rapport des DMIPS (hypothèse de modélisation, à calibrer sur carte).
DMIPS = {'H743': 1027.0, 'F407': 210.0, 'H523': 375.0}
_EXEC_FAST = ('ref_ekf', 'ref_gps_fusion', 'ref_baro_fusion', 'ref_mag_fusion', 'ctrl_pid', 'ctrl_indi', 'out',
              'hp_thread_cost', 'gcs_byte', 'gcs_msg_overhead', 'gcs_budget', 'a1_io', 'a1_backup', 'a1_hb',
              'a1_isr_cost', 'a1_timer_cost', 'part_switch')
_EXEC_A3 = ('a3_ekf', 'a3_gps')
HARDWARE = {'name': 'H743/F407'}


def apply_hardware(name='H523', p=PARAMS):
    """Met PARAMS à l'échelle d'un microcontrôleur unique pour tous les agents et pour la référence."""
    if name != 'H523' or HARDWARE['name'] == 'H523':
        return
    kf, k3 = DMIPS['H743'] / DMIPS['H523'], DMIPS['F407'] / DMIPS['H523']
    for k in _EXEC_FAST:
        p[k] *= kf
    for k in _EXEC_A3:
        p[k] *= k3
    p['tasks'] = [(d, b * kf, m * kf, sg) for d, b, m, sg in p['tasks']]
    # fenêtre de lecture de A1 dimensionnée sur le pire temps de calcul et de transmission de A3 (recommandation 2)
    p['a1_slot_offset'] = 1.2e-3
    HARDWARE.update(name='H523', k_fast=kf, k_a3=k3)


def can_fd_frame_time(nbytes, p=PARAMS):
    """Durée d'une trame CAN FD (identifiant 11 bits) : phase nominale + phase de données, bourrage ~10 %."""
    nominal_bits = 29 + 3
    crc = 17 if nbytes <= 16 else 21
    data_bits = (nbytes * 8 + crc + 4 + 5) * 1.1
    return nominal_bits / p['can_nom'] + data_bits / p['can_data']


def _ln(rng, sigma):
    return math.exp(rng.normal(0.0, sigma) - 0.5 * sigma * sigma)


def reference_sequence(law, tel_Bps, n, rng, burst=False, gcs_scale=1.0, kappa=None, p=PARAMS):
    """Latence capteur -> commande (s) et cycles manqués pour l'autopilote monoprocesseur."""
    kappa = p['kappa_mem'] if kappa is None else kappa
    L = np.full(n, np.nan)
    missed = np.zeros(n, bool)
    carry = 0.0
    backlog = 0.0  # octets de télémétrie en attente
    c_ctrl = p['ctrl_pid'] if law == 'PID' else p['ctrl_indi']
    for k in range(n):
        tel = tel_Bps
        if burst and (k * T) % 10.0 < 1.0:
            tel = max(tel_Bps, 64000.0)
        f = 1.0 + kappa * min(1.0, tel / p['tel_sat'] + 0.1)
        backlog += tel * T
        if carry >= T:  # échantillon IMU perdu : la boucle rapide n'a pas pu démarrer
            missed[k] = True
            carry -= T
            continue
        c = p['ref_ekf'] * _ln(rng, p['exec_sigma'])
        if k % 40 == 0:
            c += p['ref_gps_fusion']
        if k % 20 == 0:
            c += p['ref_baro_fusion']
        if k % 40 == 20:
            c += p['ref_mag_fusion']
        c += (c_ctrl + p['out']) * _ln(rng, p['exec_sigma'])
        c *= f
        r = carry + c
        for _ in range(2):  # interférence des fils de priorité supérieure
            r = carry + c + rng.poisson(p['hp_thread_rate'] * r) * p['hp_thread_cost']
        L[k] = r
        t = r
        # tâches coopératives dans le temps restant ; une tâche qui déborde retarde le cycle suivant
        # envoi de télémétrie : messages atomiques jusqu'à épuisement du budget
        if T - t >= p['gcs_msg_overhead'] + p['msg_min'] * p['gcs_byte']:
            t_end_budget = t + min(p['gcs_budget'], T - t)
            while backlog > 0 and t < t_end_budget:
                size = min(backlog, rng.uniform(p['msg_min'], p['msg_max']))
                t += (p['gcs_msg_overhead'] + gcs_scale * p['gcs_byte'] * size) * f
                backlog -= size
        for div, budget, mean, sg in p['tasks']:
            if k % div:
                continue
            if T - t < budget:
                continue
            t += mean * _ln(rng, sg) * f
        t *= 1.0 + p['hp_thread_rate'] * p['hp_thread_cost']
        carry = max(0.0, t - T)
        backlog = min(backlog, 4 * tel * 0.1 + 1000)  # file d'émission bornée (pertes au-delà)
    return L, missed


def smart_a1_sequence(law, tel_Bps, n, rng, p=PARAMS, **_):
    """Latence de l'agent A1 dédié : indépendante de la télémétrie (filtres d'acceptation CAN)."""
    c_ctrl = p['ctrl_pid'] if law == 'PID' else p['ctrl_indi']
    base = p['a1_io'] + c_ctrl + p['a1_backup'] + p['a1_hb'] + p['out']
    L = np.empty(n)
    for k in range(n):
        c = base * _ln(rng, p['a1_sigma'])
        r = c
        for _ in range(2):
            r = c + rng.poisson(p['a1_isr_rate'] * r) * p['a1_isr_cost'] \
                + rng.poisson(p['a1_timer_rate'] * r) * p['a1_timer_cost']
        L[k] = r
    return L, np.zeros(n, bool)


def smart_attitude_age(tel_Bps, n_a3, rng, p=PARAMS):
    """Âge de l'estimation d'attitude A3 -> A1 au moment où A1 l'utilise (s), une valeur par période A3.

    A3 échantillonne à t, calcule (EKF), émet sur le bus ; A1 la lit dans la fenêtre décalée de a1_slot_offset.
    Si la trame arrive après la fenêtre, A1 utilise la précédente (âge + période A3).
    """
    tf_att = can_fd_frame_time(p['att_bytes'])
    tf_tel = can_fd_frame_time(p['tel_frame_bytes'])
    tel_frames = tel_Bps / p['tel_frame_bytes']
    u_tel = min(0.9, tel_frames * tf_tel)
    ages = np.empty(n_a3)
    late = np.zeros(n_a3, bool)
    for j in range(n_a3):
        c = p['a3_ekf'] * _ln(rng, 0.05) + (p['a3_gps'] if j % 20 == 0 else 0.0)
        block = rng.uniform(0, tf_tel) if rng.random() < u_tel else 0.0
        arrive = c + block + tf_att
        if arrive <= p['a1_slot_offset']:
            ages[j] = p['a1_slot_offset']
        else:
            ages[j] = p['a1_slot_offset'] + p['a3_period']
            late[j] = True
    return ages, late, dict(frame_att=tf_att, frame_tel=tf_tel, bus_util_tel=u_tel)


def partitioned_sequence(law, tel_Bps, n, rng, p=PARAMS, **_):
    """Processeur unique à partitionnement temporel (type ARINC 653), conçu comme SMART-FW : la partition
    « attitude » ne contient que l'entrée IMU, la loi et la sortie ; l'EKF tourne dans une partition de navigation.
    Les autres partitions ne peuvent pas la retarder, mais le changement de contexte de l'hyperviseur et la
    contention mémoire/DMA partagée (kappa, croissante avec la télémétrie) subsistent."""
    c_ctrl = p['ctrl_pid'] if law == 'PID' else p['ctrl_indi']
    f = 1.0 + p['kappa_mem'] * min(1.0, tel_Bps / p['tel_sat'] + 0.1)
    base = p['a1_io'] + c_ctrl + p['out']
    L = np.empty(n)
    for k in range(n):
        c = base * _ln(rng, p['exec_sigma']) * f + p['part_switch']
        r = c
        for _ in range(2):  # seules les interruptions de l'ordonnanceur de partitions préemptent
            r = c + rng.poisson(p['a1_timer_rate'] * r) * p['a1_timer_cost']
        L[k] = r
    return L, np.zeros(n, bool)


SEQ = {'REF': reference_sequence, 'SMART': smart_a1_sequence, 'PART': partitioned_sequence}


def summary(L, missed):
    v = L[~np.isnan(L)] * 1e3
    p50, p95, p99 = np.percentile(v, [50, 95, 99])
    return dict(mean=v.mean(), sd=v.std(ddof=1), p50=p50, p95=p95, p99=p99, jitter=p99 - p50,
                max=v.max(), miss_rate=missed.mean(), deadline_over=(v > T * 1e3).mean())
