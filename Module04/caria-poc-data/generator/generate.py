"""
Caria POC: simulated live data for a PSA 1.6 HDi 110/112 (DV6TED4 / DV6C).

Simplified physical model, not a manufacturer recording. Each fault changes the
underlying physics, then the ECU control loops (boost, EGR via air mass,
rail pressure, smoke limiter, degraded mode) react, so a fault shows up on
several signals at once, the way it does on a real car.

Usage: python generate.py [output_dir]
"""
import json
import os
import sys

import numpy as np
import pandas as pd

DT = 0.5          # sampling period (s)
ATM = 1012.0      # atmospheric pressure (mbar)
DISP = 1.56e-3    # displacement (m3)
VE = 0.88         # volumetric efficiency


def full_air(rpm, boost_mbar, iat_c):
    """Air mass the engine can swallow with no EGR (kg/h)."""
    rho = boost_mbar * 100 / (287 * (273 + iat_c))
    return DISP * rpm / 2 * 60 * rho * VE


def mg_per_stroke(maf_kg_h, rpm):
    return maf_kg_h * 1e6 * 30 / (3600 * max(rpm, 1))


SEGMENTS = [
    # phase, duration (s), rpm start, rpm end, pedal %
    ('idle_warm', 30, 820, 820, 0),
    ('ramp_up', 4, 820, 2500, 25),
    ('hold_2500', 20, 2500, 2500, 22),
    ('ramp_down', 4, 2500, 820, 0),
    ('idle_after', 10, 820, 820, 0),
    ('road_cruise_1500', 6, 1500, 1500, 15),
    ('road_full_load', None, 1500, 4000, 100),   # ends when 4000 rpm is reached (max 22 s)
    ('road_lift_off', 4, 4000, 2500, 0),
]


def interp(x, xs, ys):
    return float(np.interp(x, xs, ys))


def simulate(fault, seed, ect_offset=0.0):
    rng = np.random.default_rng(seed)
    n = lambda s: rng.normal(0, s)  # noqa: E731

    cold_belief = fault == 'ect_stuck_low'
    idle_target = 920 if cold_belief else 820
    rows = []
    t = 0.0
    boost = ATM
    rail = 280.0
    egr_pos = 44.0
    exh_t = 170.0
    iat = 27.0
    fuel_t = 39.0 + rng.uniform(-1, 1)
    degraded = False
    dev_timer = 0.0
    rail_timer = 0.0
    soot = {'dpf_clogged': 100.0, 'ect_stuck_low': 58.0}.get(fault, 24.0 + rng.uniform(-3, 3))
    inj_corr = np.array([-0.35, 0.20, 0.10, -0.15]) + rng.normal(0, 0.08, 4)
    if fault == 'injector_leakoff_cyl2':
        inj_corr[1] = 1.65
    if fault == 'injector_overdelivery_cyl3':
        inj_corr = np.array([0.95, 1.10, -3.40, 1.05])
    rpm = idle_target
    speed = 0.0

    for phase, dur, r0, r1, pedal in SEGMENTS:
        steps = int((dur if dur else 22) / DT)
        for k in range(steps):
            road = phase.startswith('road')
            load = phase == 'road_full_load'
            frac = k / max(steps - 1, 1)

            # ---------------- engine speed
            if phase in ('idle_warm', 'idle_after'):
                rpm = idle_target + n(5)
                if fault == 'injector_overdelivery_cyl3':
                    rpm += 24 * np.sin(2 * np.pi * 1.3 * t) + n(6)
            elif load:
                pass  # integrated below from torque
            elif phase in ('ramp_up', 'ramp_down', 'road_lift_off'):
                start = idle_target if phase == 'ramp_up' else r0
                end = idle_target if phase == 'ramp_down' else r1
                rpm = start + (end - start) * frac + n(10)
            else:
                rpm = r0 + n(12)

            # ---------------- setpoints (what the ECU asks for)
            if phase in ('idle_warm', 'idle_after'):
                q_req, boost_sp, egr_rate_sp, rail_sp, vgt_base = 6.0, 1010, 0.55, 280, 35
            elif phase == 'hold_2500':
                q_req, boost_sp, egr_rate_sp, rail_sp, vgt_base = 9.5, 1180, 0.30, 550, 45
            elif phase == 'road_cruise_1500':
                q_req, boost_sp, egr_rate_sp, rail_sp, vgt_base = 11.0, 1100, 0.35, 600, 42
            elif load:
                q_req = interp(rpm, [1000, 1500, 1750, 2500, 3000, 4000], [30, 40, 44, 44, 42, 37])
                boost_sp = interp(rpm, [1000, 1500, 2000, 3000, 4000], [1300, 1750, 2250, 2250, 2150])
                egr_rate_sp = 0.0
                rail_sp = interp(rpm, [1500, 2000, 2500, 4000], [950, 1300, 1450, 1600])
                vgt_base = interp(rpm, [1500, 2500, 4000], [75, 62, 52])
            elif phase == 'road_lift_off':
                q_req, boost_sp, egr_rate_sp, rail_sp, vgt_base = 0.0, 1010, 0.20, 320, 30
            else:  # ramps
                q_req, boost_sp, egr_rate_sp, rail_sp, vgt_base = 14.0 if phase == 'ramp_up' else 3.0, 1150, 0.30, 600, 45

            if cold_belief:
                q_req += 0.8 if not load else 0
                egr_rate_sp = 0.0          # EGR inhibited on a "cold" engine
            if degraded:
                boost_sp = min(boost_sp, 1500)

            # ---------------- intake air temperature, exhaust temperature
            iat += ((27 + (11 if load else 4 if road or phase == 'hold_2500' else 0)) - iat) * 0.08 + n(0.15)

            # ---------------- boost: physical target, then first-order turbo response
            target = boost_sp
            if fault == 'boost_leak' and boost_sp > 1100:
                leak_frac = interp(boost_sp, [1100, 1500, 2250], [0.12, 0.40, 0.55])
                target = boost_sp - (boost_sp - ATM) * leak_frac
            if fault == 'vgt_stuck_closed' and boost_sp > 1100:
                over = 0.6 * (rpm - 1800) if load else 0.15 * (rpm - 1800)
                target = boost_sp + min(550, max(80, over))
                if degraded:
                    target = boost_sp + 120
            if fault == 'egr_stuck_open' and boost_sp > 1300:
                target = boost_sp - 250
            tau = 1.5 if rpm < 1800 else 0.9
            boost += (target - boost) * (DT / tau) + n(6)
            boost = max(boost, ATM - 5)

            # ---------------- VGT actuator command (closed loop on boost)
            vgt = vgt_base + 0.08 * (boost_sp - boost)
            if fault == 'vgt_stuck_closed' and boost > boost_sp + 60:
                vgt = 8 + n(1)
            vgt = float(np.clip(vgt + n(0.8), 5, 95))

            # ---------------- EGR (closed loop on measured air mass)
            maf_sp = full_air(rpm, boost_sp, iat) * (1 - egr_rate_sp)
            sensor_gain = 0.72 if fault == 'maf_drift_low' else 1.0
            fa = full_air(rpm, boost, iat)
            if egr_rate_sp > 0:
                needed_real = maf_sp / sensor_gain
                rate_cmd = float(np.clip(1 - needed_real / fa, 0.0, 0.70))
            else:
                rate_cmd = 0.0
            egr_cmd = rate_cmd * 80 + n(0.5)
            egr_cmd = float(np.clip(egr_cmd, 0, 60))
            if fault == 'egr_stuck_open':
                egr_pos = 32 + n(0.6)
            else:
                egr_pos += (egr_cmd - egr_pos) * 0.6 + n(0.4)
                egr_pos = max(egr_pos, 0.0)
            egr_rate = max(egr_pos, 0) / 80
            real_air = fa * (1 - egr_rate)
            compressor_air = real_air
            if fault == 'boost_leak':
                compressor_air += 0.6 * fa * max(boost - ATM, 0) / 1000
            maf_meas = compressor_air * sensor_gain * (1 + n(0.012))

            # ---------------- fuel quantity: request, smoke limiter, degraded mode
            q = q_req
            if load or phase == 'ramp_up':
                q = min(q, mg_per_stroke(maf_meas, rpm) / 17.5)
            if degraded:
                q = min(q, 25.0 if fault != 'dpf_clogged' else 30.0)
            if fault == 'dpf_clogged' and road:
                degraded = True
                q = min(q, 30.0)
            q = max(q + n(0.15), 0)

            # ---------------- rail pressure
            rail_target = rail_sp
            reg_duty = 20 + 0.6 * q + rail_sp / 60
            if fault == 'injector_leakoff_cyl2':
                cap = 1150 if load else rail_sp * 0.84
                rail_target = min(rail_sp, cap)
                reg_duty = 100.0 if load else reg_duty + 26
            rail += (rail_target - rail) * 0.6 + n(4)
            reg_duty = float(np.clip(reg_duty + n(0.7), 0, 100))

            # ---------------- degraded-mode logic (as an EDC would)
            if load:
                dev_timer = dev_timer + DT if abs(boost - boost_sp) > 400 else 0
                rail_timer = rail_timer + DT if rail_sp - rail > 250 else 0
                if dev_timer >= 2 or rail_timer >= 2:
                    degraded = True

            # ---------------- integrate rpm under full load from torque
            if load:
                rpm = min(rpm + 220 * (q / 42) * DT + n(4), 4000)
            if road:
                speed = rpm / 1000 * 30 + n(0.3)
            else:
                speed = 0.0

            # ---------------- exhaust and DPF
            exh_target = {True: 170 + 8.5 * q}.get(load, 170 if 'idle' in phase else 245 if phase == 'hold_2500' else 260)
            exh_t += (exh_target - exh_t) * 0.15 + n(1.5)
            flow_term = 0.35 * real_air * np.sqrt((exh_t + 273) / 473)
            if fault == 'dpf_clogged':
                flow_term *= 3.2
            dpf_dp = 4 + flow_term + n(1.2)

            # ---------------- temperatures, voltage
            ect = (11.5 + n(0.05)) if cold_belief else (88 + ect_offset + n(0.3))
            fuel_t += 0.02 + n(0.03)
            batt = (14.2 if 'idle' in phase else 14.1) + n(0.04)

            corr = inj_corr + rng.normal(0, 0.05, 4) if 'idle' in phase else inj_corr
            rows.append({
                'time_s': round(t, 1),
                'phase': phase,
                'engine_speed_rpm': round(rpm),
                'idle_speed_setpoint_rpm': idle_target,
                'vehicle_speed_kmh': round(max(speed, 0), 1),
                'accelerator_pedal_pct': round(pedal + (n(0.5) if pedal else 0), 1),
                'injected_fuel_mg_stroke': round(q, 2),
                'rail_pressure_setpoint_bar': round(rail_sp),
                'rail_pressure_measured_bar': round(rail),
                'fuel_pressure_regulator_cmd_pct': round(reg_duty, 1),
                'boost_pressure_setpoint_mbar': round(boost_sp),
                'boost_pressure_measured_mbar': round(boost),
                'turbo_actuator_cmd_pct': round(vgt, 1),
                'air_mass_setpoint_kg_h': round(maf_sp, 1),
                'air_mass_measured_kg_h': round(maf_meas, 1),
                'egr_valve_cmd_pct': round(egr_cmd, 1),
                'egr_valve_position_pct': round(max(egr_pos, 0), 1),
                'coolant_temp_c': round(ect, 1),
                'intake_air_temp_c': round(iat, 1),
                'fuel_temp_c': round(fuel_t, 1),
                'atmospheric_pressure_mbar': round(ATM + n(1.5)),
                'exhaust_temp_upstream_dpf_c': round(exh_t),
                'dpf_differential_pressure_mbar': round(dpf_dp, 1),
                'dpf_soot_load_estimate_pct': round(soot + (0.01 * t if fault != 'dpf_clogged' else 0), 1),
                'injector_correction_cyl1_mm3': round(corr[0], 2),
                'injector_correction_cyl2_mm3': round(corr[1], 2),
                'injector_correction_cyl3_mm3': round(corr[2], 2),
                'injector_correction_cyl4_mm3': round(corr[3], 2),
                'battery_voltage_v': round(batt, 2),
                'degraded_mode_active': int(degraded),
            })
            t += DT
            if load and rpm >= 4000:
                break
    return pd.DataFrame(rows)


# --------------------------------------------------------------------------
CASES = [
    # case id, fault key, seed, vehicle, engine, year, mileage, complaint, conditions, dtcs
    ('case_01', 'maf_drift_low', 11, 'Peugeot 308 1.6 HDi 110 FAP', 'DV6TED4 (9HZ), 110 ch', 2009, 214000,
     "Le client trouve que la voiture « n'avance plus », surtout en côte et pour doubler. Pas de fumée, pas de voyant. Le problème s'est installé progressivement depuis quelques mois.",
     "Permanent, plus marqué sous forte charge.", []),
    ('case_02', 'boost_leak', 22, 'Citroën C4 1.6 HDi 110 FAP', 'DV6TED4 (9HZ), 110 ch', 2008, 187000,
     "Perte de puissance à l'accélération, sifflement sous charge et un peu de fumée noire. Parfois le voyant moteur s'allume et la voiture reste bridée jusqu'au prochain démarrage.",
     "En accélération franche, à partir d'environ 2000 tr/min.",
     [{'code': 'P0299', 'description': 'Pression de suralimentation trop faible', 'status': 'mémorisé'}]),
    ('case_03', 'ect_stuck_low', 33, 'Peugeot Partner 1.6 HDi 112', 'DV6C (9HR), 112 ch', 2013, 162000,
     "L'aiguille de température reste en bas même après un long trajet, alors que le chauffage souffle chaud. Consommation en hausse et ralenti un peu plus haut que d'habitude.",
     "Permanent, moteur chaud.", []),
    ('case_04', 'egr_stuck_open', 44, 'Citroën Berlingo 1.6 HDi 110', 'DV6TED4 (9HZ), 110 ch', 2010, 241000,
     "Gros nuage de fumée noire à l'accélération et manque de reprise. Le moteur « s'étouffe » quand on appuie fort.",
     "En accélération, moteur chaud.",
     [{'code': 'P0400', 'description': 'Système de recirculation des gaz (EGR), dysfonctionnement', 'status': 'intermittent'}]),
    ('case_05', 'injector_leakoff_cyl2', 55, 'Peugeot 207 1.6 HDi 110 FAP', 'DV6TED4 (9HZ), 110 ch', 2008, 228000,
     "Démarrage long quand le moteur est chaud (il faut insister au démarreur). Perte de puissance en haut des tours, voyant orange par moments.",
     "Démarrage à chaud ; pleine charge au-delà de 3000 tr/min.",
     [{'code': 'P0087', 'description': 'Pression rail carburant trop faible', 'status': 'mémorisé'}]),
    ('case_06', 'dpf_clogged', 66, 'Peugeot 3008 1.6 HDi 112 FAP', 'DV6C (9HR), 112 ch', 2012, 176000,
     "Message « Système antipollution défaillant », perte de puissance générale. La voiture fait surtout des petits trajets en ville.",
     "Permanent depuis l'apparition du message.",
     [{'code': 'P2463', 'description': 'Filtre à particules, accumulation de suies', 'status': 'présent'}]),
    ('case_07', 'vgt_stuck_closed', 77, 'Citroën C4 Picasso 1.6 HDi 112', 'DV6C (9HR), 112 ch', 2011, 198000,
     "À-coups puis perte de puissance brutale en pleine accélération vers 3000 tr/min, voyant moteur. Tout rentre dans l'ordre après avoir coupé et remis le contact.",
     "Accélération à fond, surtout en 3e et 4e.",
     [{'code': 'P0234', 'description': 'Surpression de suralimentation', 'status': 'mémorisé'}]),
    ('case_08', 'injector_overdelivery_cyl3', 88, 'Peugeot 308 SW 1.6 HDi 112', 'DV6C (9HR), 112 ch', 2012, 205000,
     "Ralenti irrégulier, le moteur « galope » et vibre à l'arrêt. Claquement moteur plus fort qu'avant et un peu de fumée au démarrage à froid.",
     "Surtout au ralenti, moteur chaud.", []),
    ('case_09', 'none', 99, 'Citroën C3 1.6 HDi 110', 'DV6TED4 (9HZ), 110 ch', 2010, 154000,
     "Le client trouve que la voiture manque de reprise depuis qu'il a essayé celle de son beau-frère. Pas de voyant, pas de fumée, pas de bruit particulier.",
     "Impression générale du client, rien de précis.", []),
]

ANSWERS = {
    'maf_drift_low': {
        'fault_fr': 'Débitmètre d\'air (MAF) encrassé, lit environ 28% trop bas',
        'part': 'Débitmètre d\'air',
        'key_evidence': [
            'Pleine charge : air mesuré nettement sous la consigne alors que la suralimentation suit sa consigne.',
            'Ralenti et 2500 tr/min : commande EGR anormalement basse (le calculateur ferme l\'EGR pour retrouver l\'air qu\'il croit manquer).',
            'Débit injecté plafonné par le limiteur de fumée : manque de puissance sans fumée.',
            'Pas de code défaut : la dérive reste dans des valeurs plausibles.'],
        'confirm_test': 'Comparer le débit d\'air mesuré au ralenti et à 2500 tr/min avec la valeur attendue, débrancher le débitmètre pour voir si le comportement change, ou monter un débitmètre de contrôle.',
        'plausible_alternatives': ['Fuite d\'air entre débitmètre et turbo', 'Filtre à air colmaté'],
    },
    'boost_leak': {
        'fault_fr': 'Fuite du circuit de suralimentation (durite d\'échangeur fendue ou collier desserré)',
        'part': 'Durite / échangeur de suralimentation',
        'key_evidence': [
            'Pleine charge : pression de suralimentation mesurée très inférieure à la consigne (écart > 400 mbar).',
            'Commande turbo à 95% au début de l\'accélération puis toujours haute (70 à 85%) : le calculateur ferme la géométrie sans obtenir la pression.',
            'Air mesuré au débitmètre trop élevé pour la pression obtenue (comparé à la référence) : l\'air passe par le débitmètre puis s\'échappe par la fuite. Le calculateur injecte en conséquence, d\'où la fumée noire.',
            'Mode dégradé déclenché pendant l\'essai, code P0299. Ralenti et 2500 tr/min à vide quasi normaux.'],
        'confirm_test': 'Mettre le circuit de suralimentation sous pression (1 à 1,5 bar) ou faire un test fumée, et inspecter durites, échangeur et colliers.',
        'plausible_alternatives': ['Géométrie variable du turbo grippée ouverte', 'Électrovanne / dépression de commande du turbo défaillante'],
    },
    'ect_stuck_low': {
        'fault_fr': 'Sonde de température de liquide de refroidissement défaillante (reste figée vers 11 °C)',
        'part': 'Sonde de température moteur',
        'key_evidence': [
            'Température liquide figée vers 11,5 °C sur tout l\'enregistrement, alors que l\'échappement dépasse 500 °C et que le carburant est vers 40 °C.',
            'Le calculateur applique une stratégie moteur froid : consigne de ralenti 920 tr/min, EGR coupée, débit au ralenti majoré.',
            'Estimation de charge FAP plus haute que la normale (régénérations inhibées sur moteur « froid »).',
            'Pas de code : la valeur reste dans la plage plausible du capteur.'],
        'confirm_test': 'Comparer la température lue à la température réelle (thermomètre infrarouge sur le boîtier de sortie d\'eau), mesurer la résistance de la sonde.',
        'plausible_alternatives': ['Faisceau / connecteur de la sonde', 'Thermostat bloqué ouvert (mais la température resterait variable, pas figée)'],
    },
    'egr_stuck_open': {
        'fault_fr': 'Vanne EGR encrassée, bloquée ouverte à environ 32%',
        'part': 'Vanne EGR',
        'key_evidence': [
            'Position EGR figée vers 32% alors que la commande descend à 0% en pleine charge (et monte vers 44% au ralenti sans que la vanne suive).',
            'Air mesuré très inférieur à la consigne en pleine charge et à 2500 tr/min.',
            'Débit injecté fortement limité, suralimentation un peu basse et commande turbo haute : moins d\'énergie à l\'échappement.',
            'Mode dégradé possible, code EGR intermittent.'],
        'confirm_test': 'Test actionneur de la vanne EGR à l\'outil de diagnostic (position commandée vs recopie), dépose et contrôle visuel de l\'encrassement.',
        'plausible_alternatives': ['Débitmètre d\'air défaillant', 'Fuite de suralimentation'],
    },
    'injector_leakoff_cyl2': {
        'fault_fr': 'Injecteur n°2 avec fuite de retour excessive',
        'part': 'Injecteur cylindre 2',
        'key_evidence': [
            'Pression rail mesurée sous la consigne à toutes les charges (environ -16% au ralenti, plafonnée vers 1150 bar en pleine charge).',
            'Commande du régulateur de débit carburant élevée au ralenti et saturée à 100% en pleine charge.',
            'Correction de débit de l\'injecteur 2 nettement plus haute que les autres.',
            'Mode dégradé déclenché, code P0087.'],
        'confirm_test': 'Test des débits de retour injecteurs en éprouvettes (moteur au ralenti puis au démarreur) : l\'injecteur 2 doit renvoyer nettement plus que les autres.',
        'plausible_alternatives': ['Pompe haute pression fatiguée', 'Régulateur de débit carburant défaillant', 'Filtre à gazole colmaté / prise d\'air basse pression'],
    },
    'dpf_clogged': {
        'fault_fr': 'Filtre à particules colmaté (régénérations non abouties, usage urbain)',
        'part': 'Filtre à particules',
        'key_evidence': [
            'Pression différentielle FAP environ trois fois supérieure à la normale à tous les régimes.',
            'Estimation de charge en suies à 100%.',
            'Mode dégradé actif pendant tout l\'essai routier, code P2463.',
            'Suralimentation, air et pression rail conformes à leurs consignes.'],
        'confirm_test': 'Contrôler le capteur de pression différentielle et ses tuyaux, vérifier le niveau d\'additif FAP, lancer une régénération forcée à l\'outil puis recontrôler la pression différentielle.',
        'plausible_alternatives': ['Capteur de pression différentielle ou tuyau de prise de pression défectueux', 'Manque d\'additif FAP'],
    },
    'vgt_stuck_closed': {
        'fault_fr': 'Turbo à géométrie variable grippé (calaminé) en position fermée',
        'part': 'Turbocompresseur (géométrie variable)',
        'key_evidence': [
            'Surpression : pression mesurée au-dessus de la consigne, l\'écart grandit avec le régime et dépasse 400 mbar vers 2700-2900 tr/min en charge.',
            'Commande turbo au minimum (environ 8%) sans effet sur la pression.',
            'Déjà en surpression à 2500 tr/min à vide (environ 1290 mbar pour 1180 de consigne), avec une commande turbo à 8% contre environ 45% sur un moteur sain.',
            'Mode dégradé déclenché en pleine accélération, code P0234.'],
        'confirm_test': 'Test actionneur turbo à l\'outil et contrôle du libre mouvement de la tige de commande de géométrie, puis vérification de l\'électrovanne et de la dépression.',
        'plausible_alternatives': ['Électrovanne de régulation turbo bloquée', 'Capteur de pression de suralimentation qui dérive vers le haut'],
    },
    'injector_overdelivery_cyl3': {
        'fault_fr': 'Injecteur n°3 qui sur-injecte (usure)',
        'part': 'Injecteur cylindre 3',
        'key_evidence': [
            'Correction de débit de l\'injecteur 3 vers -3,4 mm3/cp (le calculateur le réduit fortement), les trois autres compensent vers +1.',
            'Régime de ralenti qui oscille d\'environ ±25 tr/min (moteur qui « galope »).',
            'Le reste (suralimentation, air, rail) est conforme.',
            'Pas de code défaut tant que la correction reste dans les limites.'],
        'confirm_test': 'Relire les corrections de débit au ralenti moteur chaud, faire un test d\'équilibrage, et contrôler l\'injecteur 3 au banc ou le permuter avec un autre cylindre.',
        'plausible_alternatives': ['Joint cuivre d\'injecteur 3 non étanche (claquement, calamine)', 'Compression faible sur un cylindre'],
    },
    'none': {
        'fault_fr': 'Aucun défaut moteur : enregistrement sain',
        'part': 'Aucune pièce à remplacer',
        'key_evidence': [
            'Toutes les mesures suivent leurs consignes (suralimentation, air, rail).',
            'Montée de 1500 à 4000 tr/min en pleine charge dans un temps normal, sans mode dégradé.',
            'Corrections d\'injecteurs dans ±0,5 mm3/cp, pression FAP normale.'],
        'confirm_test': 'Essai comparatif avec un véhicule identique ; vérifier les éléments hors gestion moteur (pression des pneus, freins qui frottent, embrayage qui patine).',
        'plausible_alternatives': ['Embrayage qui patine', 'Frein qui frotte'],
    },
}


def main(out):
    os.makedirs(os.path.join(out, 'reference'), exist_ok=True)
    os.makedirs(os.path.join(out, 'cases'), exist_ok=True)
    os.makedirs(os.path.join(out, 'answer_key'), exist_ok=True)

    ref = simulate('none', 1)
    ref.to_csv(os.path.join(out, 'reference', 'healthy_baseline_live_data.csv'), index=False)
    json.dump({
        'id': 'reference_healthy',
        'vehicle': 'Peugeot 308 1.6 HDi 110 FAP',
        'engine': 'DV6TED4 (9HZ), 110 ch',
        'description': 'Enregistrement de référence d\'un moteur sain, même protocole d\'essai que les cas. Sert de point de comparaison.',
    }, open(os.path.join(out, 'reference', 'healthy_baseline_info.json'), 'w'), ensure_ascii=False, indent=2)

    key = {}
    for cid, fault, seed, car, engine, year, km, complaint, cond, dtcs in CASES:
        df = simulate(fault, seed)
        df.to_csv(os.path.join(out, 'cases', f'{cid}_live_data.csv'), index=False)
        json.dump({
            'case_id': cid,
            'vehicle': {'model': car, 'engine': engine, 'year': year, 'mileage_km': km},
            'customer_complaint': complaint,
            'when_it_happens': cond,
            'dtcs': dtcs,
            'recording': f'{cid}_live_data.csv',
            'test_protocol': 'Ralenti moteur chaud, montée et maintien à 2500 tr/min à vide, retour au ralenti, puis essai routier en 3e : stabilisé à 1500 tr/min puis pleine charge jusqu\'à 4000 tr/min, puis lever de pied.',
        }, open(os.path.join(out, 'cases', f'{cid}_symptom.json'), 'w'), ensure_ascii=False, indent=2)
        key[cid] = {'fault_key': fault, **ANSWERS[fault]}
    json.dump(key, open(os.path.join(out, 'answer_key', 'answer_key.json'), 'w'), ensure_ascii=False, indent=2)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), '..'))
