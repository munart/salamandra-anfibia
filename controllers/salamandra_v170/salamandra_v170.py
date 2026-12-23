from controller import Supervisor
import json
import math
import socket
import os

# DIAGNOSTICA_PERCORSO_CONTROLLER
print("CONTROLLER FILE ATTIVO:", os.path.abspath(__file__), flush=True)
print("CONTROLLER CARTELLA ATTIVA:", os.getcwd(), flush=True)
# =========================================================
# 1. INIZIALIZZAZIONE WEBOTS E SALVATAGGIO DELLO STATO
# =========================================================

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
if timestep <= 0:
    raise RuntimeError("Timestep Webots non valido.")

dt = timestep / 1000.0
node = robot.getSelf()

# Il tracking globale ogni timestep (0 ms) e' disattivato: nel pilot ibrido
# monitoriamo soltanto i quattro sottoalberi degli arti, a intervalli di 80 ms.
# Questo riduce sensibilmente il traffico Supervisor e il carico della GUI.
CONTACT_TRACKING_ENABLED = False
LIMB_CONTACT_TRACKING_ENABLED = False
# Un solo stream di contatti sul Robot root (Solid senza parent Solid),
# con inclusione dei discendenti. I contatti vengono poi associati ai quattro
# arti usando la distanza dai riferimenti geometrici di femore, tibia e piede.
LIMB_CONTACT_TRACKING_PERIOD_MS = 100
LIMB_CONTACT_SOLID_NAMES = (
    "SOLID_LEG_1", "SOLID_LEG_2", "SOLID_LEG_3", "SOLID_LEG_4"
)
HYBRID_SENSOR_PERIOD_S = 0.10
HYBRID_SENSOR_EVERY_STEPS = max(1, round(HYBRID_SENSOR_PERIOD_S / dt))
HYBRID_FRONT_CONTACT_LOSS_CONFIRM_S = 0.40
HYBRID_REAR_CONTACT_LOSS_CONFIRM_S = 0.60
HYBRID_REAR_FOLD_MIN_IMMERSED_CENTERS = 7
HYBRID_LEG_FOLD_TAU_S = 0.12
HYBRID_REAR_LEG_FOLD_TAU_S = 0.16
HYBRID_CONTACT_HISTORY_SAMPLES = 8  # finestra mobile di 0.8 s, campionata ogni 100 ms
HYBRID_FRONT_NO_CONTACT_RATIO = 0.75
HYBRID_REAR_NO_CONTACT_RATIO = 0.75
# Se le posteriori continuano a registrare contatti ma il robot non avanza,
# quei contatti possono essere semplice trascinamento sulla rampa e non spinta utile.
HYBRID_REAR_STALL_WINDOW_S = 1.0
HYBRID_REAR_STALL_MIN_PROGRESS_M = 0.010
HYBRID_REAR_STALL_MIN_BLEND = 0.70
HYBRID_REAR_STALL_MIN_IMMERSED_CENTERS = 6
HYBRID_REAR_STALL_MIN_FRONT_FOLD = 0.65
CONTACT_ASSIGN_THRESHOLDS_M = {"leg_root": 0.040, "tibia_root": 0.060, "foot_center": 0.032}
FOOT_CENTER_LOCAL_POSITIONS_M = {
    1: (-0.045, -0.002, -0.0055),
    2: ( 0.045,  0.002,  0.0055),
    3: (-0.045, -0.002, -0.0055),
    4: ( 0.045,  0.002,  0.0055),
}


# DEF dei 16 Solid individuati e verificati dopo la conversione del PROTO
# Salamander in Base Nodes. La scansione si arresta se il mondo caricato non
# contiene questi DEF pubblici: evita una nuova analisi con associazioni vuote.
SOLID_DEFINITIONS = [
    ("SOLID_THORAX", "TRONCO"),
    ("SEGMENT_1", "TRONCO"),
    ("SEGMENT_2", "TRONCO"),
    ("SEGMENT_3", "TRONCO"),
    ("SEGMENT_PELVIS", "TRONCO"),
    ("SEGMENT_4", "TRONCO"),
    ("SEGMENT_5", "TRONCO"),
    ("SEGMENT_6", "TRONCO"),
    ("SOLID_LEG_1", "ZAMPA_ANTERIORE"),
    ("JOINT_TIBIA_1", "ZAMPA_ANTERIORE"),
    ("SOLID_LEG_2", "ZAMPA_ANTERIORE"),
    ("JOINT_TIBIA_2", "ZAMPA_ANTERIORE"),
    ("SOLID_LEG_3", "ZAMPA_POSTERIORE"),
    ("JOINT_TIBIA_3", "ZAMPA_POSTERIORE"),
    ("SOLID_LEG_4", "ZAMPA_POSTERIORE"),
    ("JOINT_TIBIA_4", "ZAMPA_POSTERIORE"),
]


def build_solid_node_map():
    """Recupera i 16 Solid pubblici; richiede il mondo convertito in Base Nodes."""
    mapped = {}
    errors = []
    for def_name, category in SOLID_DEFINITIONS:
        solid_node = robot.getFromDef(def_name)
        if solid_node is None:
            errors.append(f"{def_name}: DEF non trovato")
            continue
        try:
            solid_id = int(solid_node.getId())
        except Exception as exc:
            solid_id = -1
            errors.append(f"{def_name}: ID non leggibile ({exc})")
        if solid_id < 0:
            errors.append(f"{def_name}: ID pubblico non valido ({solid_id})")
            continue
        try:
            # Streaming delle pose a 100 ms: evita richieste Supervisor ripetute
            # per ciascuno dei 16 Solid durante il controllo in tempo reale.
            solid_node.enablePoseTracking(LIMB_CONTACT_TRACKING_PERIOD_MS)
        except Exception as exc:
            errors.append(f"{def_name}: pose tracking non disponibile ({exc})")
            continue
        mapped[def_name] = {
            "node": solid_node,
            "id": solid_id,
            "category": category,
        }

    if errors or len(mapped) != len(SOLID_DEFINITIONS):
        details = "; ".join(errors) if errors else "mappatura incompleta"
        raise RuntimeError(
            "I 16 Solid non sono tutti accessibili. Apri il mondo salvato "
            "dopo 'Convert to Base Node(s)' e verifica i DEF. Dettagli: " + details
        )

    print("\nMAPPATURA SOLID BASE NODES (DEF / CATEGORIA / ID)")
    for def_name, category in SOLID_DEFINITIONS:
        print("  {:<20} {:<20} ID={}".format(
            def_name, category, mapped[def_name]["id"]
        ))
    print("Solid accessibili: {}/{}".format(len(mapped), len(SOLID_DEFINITIONS)))
    return mapped


def enable_limb_contact_tracking():
    """Abilita i contatti sul Robot root e include tutti i Solid discendenti.

    Webots richiede che getContactPoints venga interrogato su un Solid senza
    parent Solid: i quattro SOLID_LEG_i sono invece Solid annidati nel tronco.
    Per questo non interroghiamo più i singoli Solid annidati.
    """
    global LIMB_CONTACT_TRACKING_ENABLED, CONTACT_TRACKING_ENABLED
    try:
        node.enableContactPointsTracking(LIMB_CONTACT_TRACKING_PERIOD_MS, True)
    except Exception as exc:
        LIMB_CONTACT_TRACKING_ENABLED = False
        CONTACT_TRACKING_ENABLED = False
        raise RuntimeError(
            "Impossibile abilitare il tracking contatti sul Robot root: " + str(exc)
        ) from exc
    LIMB_CONTACT_TRACKING_ENABLED = True
    CONTACT_TRACKING_ENABLED = True
    print(
        "Tracking contatti attivo sul Robot root, discendenti inclusi; "
        f"periodo {LIMB_CONTACT_TRACKING_PERIOD_MS} ms."
    )


def _world_point_from_local(solid_node, local_point):
    """Trasforma un punto locale del Solid in coordinate globali."""
    position = [float(v) for v in solid_node.getPosition()]
    rotation = [float(v) for v in solid_node.getOrientation()]
    lx, ly, lz = (float(v) for v in local_point)
    return [
        position[0] + rotation[0] * lx + rotation[1] * ly + rotation[2] * lz,
        position[1] + rotation[3] * lx + rotation[4] * ly + rotation[5] * lz,
        position[2] + rotation[6] * lx + rotation[7] * ly + rotation[8] * lz,
    ]


def _distance3(a, b):
    return math.sqrt(
        (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2
    )


def get_limb_contact_counts():
    """Mappa i punti di contatto root sui quattro arti per prossimità geometrica.

    ContactPoint espone il punto globale e l'ID dell'altro nodo, ma non il DEF
    del Solid robot che ha generato il contatto. Si assegna quindi ogni punto
    al riferimento d'arto più vicino: centro del femore, radice tibia o centro
    geometrico del piede. Un punto viene assegnato a un solo arto.
    """
    global hybrid_root_contact_points, hybrid_unmapped_contact_points
    if not LIMB_CONTACT_TRACKING_ENABLED:
        raise RuntimeError("Tracking contatti root non attivo.")

    contact_points = node.getContactPoints(True) or []
    hybrid_root_contact_points = len(contact_points)
    counts = {name: 0 for name in LIMB_CONTACT_SOLID_NAMES}

    anchors = {}
    for leg_index in range(1, 5):
        leg_name = f"SOLID_LEG_{leg_index}"
        tibia_name = f"JOINT_TIBIA_{leg_index}"
        leg_node = SOLID_NODES[leg_name]["node"]
        tibia_node = SOLID_NODES[tibia_name]["node"]
        anchors[leg_name] = [
            ([float(v) for v in leg_node.getPosition()], CONTACT_ASSIGN_THRESHOLDS_M["leg_root"]),
            ([float(v) for v in tibia_node.getPosition()], CONTACT_ASSIGN_THRESHOLDS_M["tibia_root"]),
            (_world_point_from_local(tibia_node, FOOT_CENTER_LOCAL_POSITIONS_M[leg_index]),
             CONTACT_ASSIGN_THRESHOLDS_M["foot_center"]),
        ]

    unmapped = 0
    for point in contact_points:
        world_point, _other_node_id = _get_contact_point_values(point)
        best_name = None
        best_score = float("inf")
        for leg_name, leg_anchors in anchors.items():
            for anchor_position, threshold in leg_anchors:
                score = _distance3(world_point, anchor_position) / threshold
                if score < best_score:
                    best_score = score
                    best_name = leg_name
        if best_name is not None and best_score <= 1.0:
            counts[best_name] += 1
        else:
            unmapped += 1

    hybrid_unmapped_contact_points = unmapped
    return counts


SOLID_NODES = {}


def _get_contact_point_values(contact_point):
    """Estrae punto globale e ID del nodo associato da ContactPoint Webots."""
    if hasattr(contact_point, "getPoint"):
        world_point = contact_point.getPoint()
    else:
        world_point = contact_point.point

    if hasattr(contact_point, "getNodeId"):
        node_id = int(contact_point.getNodeId())
    else:
        node_id = int(contact_point.node_id)
    return [float(v) for v in world_point], node_id


def get_contact_points_local(include_descendants=True):
    """Ritorna i contatti in coordinate globali e locali al frame del robot."""
    try:
        contacts = node.getContactPoints(bool(include_descendants)) or []
    except Exception as error:
        # Il chiamante conserva un campo contact_api_error per segnalare il problema.
        raise RuntimeError(
            f"getContactPoints(includeDescendants={include_descendants}) non riuscito: {error}"
        ) from error

    root_position = [float(v) for v in node.getPosition()]
    rotation = [float(v) for v in node.getOrientation()]  # matrice 3x3 row-major
    result = []
    for contact_point in contacts:
        world_point, other_node_id = _get_contact_point_values(contact_point)
        dx = world_point[0] - root_position[0]
        dy = world_point[1] - root_position[1]
        dz = world_point[2] - root_position[2]

        # Trasformazione inversa: p_local = R^T * (p_world - t).
        local_point = [
            rotation[0] * dx + rotation[3] * dy + rotation[6] * dz,
            rotation[1] * dx + rotation[4] * dy + rotation[7] * dz,
            rotation[2] * dx + rotation[5] * dy + rotation[8] * dz,
        ]

        other_node = None
        try:
            other_node = robot.getFromId(other_node_id)
        except Exception:
            other_node = None
        other_def = ""
        other_type = ""
        if other_node is not None:
            try:
                other_def = str(other_node.getDef() or "")
            except Exception:
                pass
            try:
                other_type = str(other_node.getTypeName() or "")
            except Exception:
                pass

        result.append({
            "world": [round(v, 6) for v in world_point],
            "local": [round(v, 6) for v in local_point],
            "other_node_id": other_node_id,
            "other_node_def": other_def,
            "other_node_type": other_type,
        })
    return result


def get_contact_snapshot():
    """Snapshot iniziale: Solid principale vs robot completo."""
    root_contacts = get_contact_points_local(False)
    all_contacts = get_contact_points_local(True)
    return root_contacts, all_contacts


def _world_to_local(world_point, origin, orientation):
    """Converte un punto globale nel frame di un nodo (matrice row-major)."""
    dx = world_point[0] - origin[0]
    dy = world_point[1] - origin[1]
    dz = world_point[2] - origin[2]
    return [
        orientation[0] * dx + orientation[3] * dy + orientation[6] * dz,
        orientation[1] * dx + orientation[4] * dy + orientation[7] * dz,
        orientation[2] * dx + orientation[5] * dy + orientation[8] * dz,
    ]


def get_solid_contact_snapshot():
    """Interroga ciascuno dei 16 Solid separatamente, senza includere i discendenti."""
    counts = {}
    contact_rows = []
    api_errors = {}

    robot_position = [float(v) for v in node.getPosition()]
    robot_orientation = [float(v) for v in node.getOrientation()]

    for def_name, _category in SOLID_DEFINITIONS:
        item = SOLID_NODES[def_name]
        solid_node = item["node"]
        try:
            points = solid_node.getContactPoints(False) or []
            counts[def_name] = len(points)
            solid_position = [float(v) for v in solid_node.getPosition()]
            solid_orientation = [float(v) for v in solid_node.getOrientation()]

            for contact_point in points:
                world_point, associated_node_id = _get_contact_point_values(contact_point)
                robot_local = _world_to_local(
                    world_point, robot_position, robot_orientation
                )
                solid_local = _world_to_local(
                    world_point, solid_position, solid_orientation
                )
                other_node = None
                try:
                    other_node = robot.getFromId(associated_node_id)
                except Exception:
                    other_node = None
                other_node_def = ""
                other_node_type = ""
                if other_node is not None:
                    try:
                        other_node_def = str(other_node.getDef() or "")
                    except Exception:
                        pass
                    try:
                        other_node_type = str(other_node.getTypeName() or "")
                    except Exception:
                        pass
                contact_rows.append({
                    "solid_def": def_name,
                    "category": item["category"],
                    "solid_id": item["id"],
                    "world": [round(v, 6) for v in world_point],
                    "robot_local": [round(v, 6) for v in robot_local],
                    "solid_local": [round(v, 6) for v in solid_local],
                    "associated_node_id": associated_node_id,
                    "other_node_def": other_node_def,
                    "other_node_type": other_node_type,
                })
        except Exception as exc:
            counts[def_name] = -1  # -1 = interrogazione fallita, non assenza di contatto
            api_errors[def_name] = str(exc)

    return counts, contact_rows, api_errors


def get_center_of_mass_position():
    """Restituisce il centro di massa globale del robot e dei suoi Solid discendenti."""
    com = [float(value) for value in node.getCenterOfMass()]
    if len(com) != 3 or not all(math.isfinite(value) for value in com):
        raise RuntimeError(
            "Centro di massa non disponibile: getCenterOfMass() ha restituito valori non validi."
        )
    return com


translation_field = node.getField("translation")
rotation_field = node.getField("rotation")
if translation_field is None or rotation_field is None:
    raise RuntimeError("Impossibile accedere ai campi translation/rotation.")


def compose_global_yaw_correction_sfr(rotation_sfr, correction_rad):
    """Applica una rotazione attorno allo Z globale preservando roll e pitch iniziali."""
    ax, ay, az, angle = [float(v) for v in rotation_sfr]
    axis_norm = math.sqrt(ax * ax + ay * ay + az * az)
    if axis_norm < 1e-12 or abs(angle) < 1e-12:
        q0 = [1.0, 0.0, 0.0, 0.0]
    else:
        ax, ay, az = ax / axis_norm, ay / axis_norm, az / axis_norm
        sh = math.sin(angle / 2.0)
        q0 = [math.cos(angle / 2.0), ax * sh, ay * sh, az * sh]

    half = float(correction_rad) / 2.0
    cw, sz = math.cos(half), math.sin(half)
    w, x, y, z = q0
    # q_corrected = q_global_z * q_initial
    qw = cw * w - sz * z
    qx = cw * x - sz * y
    qy = cw * y + sz * x
    qz = cw * z + sz * w
    qnorm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    qw, qx, qy, qz = qw / qnorm, qx / qnorm, qy / qnorm, qz / qnorm
    if qw < 0.0:
        qw, qx, qy, qz = -qw, -qx, -qy, -qz
    vector_norm = math.sqrt(qx * qx + qy * qy + qz * qz)
    if vector_norm < 1e-12:
        return [0.0, 0.0, 1.0, 0.0]
    corrected_angle = 2.0 * math.atan2(vector_norm, max(-1.0, min(1.0, qw)))
    return [qx / vector_norm, qy / vector_norm, qz / vector_norm, corrected_angle]

def get_robot_forward_heading_yaw_deg():
    """Heading globale dell'asse longitudinale locale +X del robot."""
    matrix = [float(v) for v in node.getOrientation()]
    if len(matrix) != 9:
        raise RuntimeError("Matrice orientamento Robot non valida.")
    return math.degrees(math.atan2(matrix[3], matrix[0]))

def wrap_degrees(angle_deg):
    return (float(angle_deg) + 180.0) % 360.0 - 180.0

RESET_STATE_NAME = "salamandra_v6_1_initial_state"
node.saveState(RESET_STATE_NAME)
initial_com_position = get_center_of_mass_position()
if all(abs(value) < 1e-12 for value in initial_com_position) and any(
    abs(value) > 0.1 for value in node.getPosition()
):
    raise RuntimeError(
        "getCenterOfMass() ha restituito [0, 0, 0]: verifica che il Solid della salamandra "
        "disponga di un nodo Physics."
    )
print("POSIZIONE INIZIALE SALVATA:", node.getPosition())
print("CENTRO DI MASSA INIZIALE:", initial_com_position)
print("Stato iniziale completo della salamandra salvato.")


# =========================================================
# 1B. VOLUME FLUIDO WEBOTS (LETTURA, NESSUNA MODIFICA FISICA)
# =========================================================

WATER_VOLUME = None
WATER_SAMPLE_EVERY_STEPS = max(1, round(0.10 / dt))  # 100 ms; riduce telemetria e JSON TCP


def read_water_volume_bounds():
    """Legge il box del nodo DEF WATER e ne ricava i limiti AABB globali.

    Il mondo Salamandra usa un Fluid con boundingObject Shape/Box, senza
    rotazione. La funzione interrompe la prova se la geometria non corrisponde,
    invece di inventare una quota dell'acqua.
    """
    water_node = robot.getFromDef("WATER")
    if water_node is None:
        raise RuntimeError('Nodo DEF "WATER" non trovato nel mondo Webots.')

    translation_field = water_node.getField("translation")
    rotation_field = water_node.getField("rotation")
    bounding_field = water_node.getField("boundingObject")
    if translation_field is None or rotation_field is None or bounding_field is None:
        raise RuntimeError("Il nodo WATER non espone i campi attesi.")

    translation = [float(v) for v in translation_field.getSFVec3f()]
    rotation = [float(v) for v in rotation_field.getSFRotation()]
    if abs(rotation[3]) > 1e-8:
        raise RuntimeError(
            "Il pilot misura il volume acqua come box allineato agli assi; "
            "il nodo WATER risulta ruotato."
        )

    shape_node = bounding_field.getSFNode()
    if shape_node is None:
        raise RuntimeError("WATER.boundingObject è vuoto.")
    geometry_field = shape_node.getField("geometry")
    if geometry_field is None:
        raise RuntimeError("Il boundingObject di WATER non è una Shape attesa.")
    geometry_node = geometry_field.getSFNode()
    if geometry_node is None or str(geometry_node.getTypeName()) != "Box":
        raise RuntimeError("Il boundingObject di WATER non è un Box.")
    size_field = geometry_node.getField("size")
    if size_field is None:
        raise RuntimeError("Impossibile leggere la dimensione del box d'acqua.")
    size = [float(v) for v in size_field.getSFVec3f()]

    name_field = water_node.getField("name")
    density_field = water_node.getField("density")
    viscosity_field = water_node.getField("viscosity")
    stream_field = water_node.getField("streamVelocity")
    fluid_name = name_field.getSFString() if name_field is not None else ""
    density = density_field.getSFFloat() if density_field is not None else float("nan")
    viscosity = viscosity_field.getSFFloat() if viscosity_field is not None else float("nan")
    stream = [float(v) for v in stream_field.getSFVec3f()] if stream_field is not None else [0.0, 0.0, 0.0]

    half = [v / 2.0 for v in size]
    return {
        "name": str(fluid_name),
        "density_kg_m3": float(density),
        "viscosity_pa_s": float(viscosity),
        "stream_velocity_m_s": stream,
        "center_m": translation,
        "size_m": size,
        "x_min_m": translation[0] - half[0],
        "x_max_m": translation[0] + half[0],
        "y_min_m": translation[1] - half[1],
        "y_max_m": translation[1] + half[1],
        "z_min_m": translation[2] - half[2],
        "z_surface_m": translation[2] + half[2],
    }


def position_inside_water_volume(position):
    """True se il punto cade nel bounding box del Fluid; non è una frazione immersa."""
    if WATER_VOLUME is None:
        return False
    x, y, z = (float(position[0]), float(position[1]), float(position[2]))
    return (
        WATER_VOLUME["x_min_m"] <= x <= WATER_VOLUME["x_max_m"]
        and WATER_VOLUME["y_min_m"] <= y <= WATER_VOLUME["y_max_m"]
        and WATER_VOLUME["z_min_m"] <= z <= WATER_VOLUME["z_surface_m"]
    )


def get_solid_centers_inside_water():
    """Restituisce i centri dei Solid del robot nel box d'acqua (indicatore geometrico)."""
    inside = []
    for def_name, _category in SOLID_DEFINITIONS:
        item = SOLID_NODES.get(def_name)
        if item is None:
            continue
        solid_position = item["node"].getPosition()
        if position_inside_water_volume(solid_position):
            inside.append(def_name)
    return inside


# =========================================================
# 2. MOTORI
# =========================================================

body_motors = [robot.getDevice(f"motor_{i}") for i in range(1, 7)]
leg_motors = [robot.getDevice(f"motor_leg_{i}") for i in range(1, 5)]
fold_motors = [robot.getDevice(f"motor_fold_{i}") for i in range(1, 5)]

# I motori fold del precedente mondo sperimentale sono opzionali e vengono
# mantenuti a zero. Il ripiegamento acquatico corretto usa l'asse originale
# motor_leg, ruotato staticamente di circa 90 gradi.
if any(motor is None for motor in body_motors + leg_motors):
    raise RuntimeError("Motori body o leg mancanti. Verificare il mondo Base Nodes della salamandra.")


# =========================================================
# 3. PARAMETRI CPG OTTIMIZZATO E CURRICULUM MULTI-PENDENZA
# =========================================================

alpha = 10.0
coupling = 2.0

DEFAULT_FREQUENCY = 1.30
DEFAULT_BODY_AMPLITUDE = 0.28
LEG_AMPLITUDE = 0.45
BODY_PHASE_SHIFT = 0.85
LEG_PHASE_OFFSET = math.pi

# Intervalli PPO V8 centrati sui parametri del CPG ottimizzato.
ACTION_BOUNDS = [
    (1.20, 1.40),  # Frequenza (Hz), neutro 1.30
    (0.25, 0.31),  # Ampiezza tronco, neutro 0.28
    (0.40, 0.50),  # Ampiezza zampe, neutro 0.45
]

# V8 mantiene la dinamica CPG di base e rende adattiva anche l'ampiezza degli arti.
COM_OFFSET_SCALE_M = 0.15
COM_VELOCITY_SCALE_M_S = 0.40
GLOBAL_SLOPE_LIMIT_DEG = 10.0
BODY_LATERAL_REWARD_WEIGHT = 0.35
COM_LATERAL_REWARD_WEIGHT = 0.45
COM_VELOCITY_REWARD_WEIGHT = 0.03
SMOOTHNESS_REWARD_WEIGHT = 0.004

# Geometria: DEF GND -> children[1] è la seconda Pose (rampa).
# Il nodo FLOOR genitore ha trasformazione identità; anche GND è un Group.
GND_NODE = robot.getFromDef("GND")
if GND_NODE is None:
    raise RuntimeError(
        'Nodo DEF "GND" non trovato. Verifica il nome nel Scene Tree di Webots.'
    )

gnd_children_field = GND_NODE.getField("children")
if gnd_children_field is None or gnd_children_field.getCount() < 2:
    raise RuntimeError(
        'DEF GND non contiene una seconda Pose nel campo "children".'
    )

RAMP_POSE = gnd_children_field.getMFNode(1)
if RAMP_POSE is None:
    raise RuntimeError("Impossibile ottenere la seconda Pose di DEF GND.")

RAMP_TRANSLATION_FIELD = RAMP_POSE.getField("translation")
RAMP_ROTATION_FIELD = RAMP_POSE.getField("rotation")
if RAMP_TRANSLATION_FIELD is None or RAMP_ROTATION_FIELD is None:
    raise RuntimeError("La seconda Pose non espone translation/rotation.")

# Legge i valori realmente presenti nel mondo Webots all'avvio.
BASE_RAMP_TRANSLATION = list(RAMP_TRANSLATION_FIELD.getSFVec3f())
BASE_RAMP_ROTATION = list(RAMP_ROTATION_FIELD.getSFRotation())
RAMP_SIZE_X = 8.0
RAMP_SIZE_Y = 5.74
RAMP_THICKNESS = 0.001
RAMP_HALF_Y = RAMP_SIZE_Y / 2.0
RAMP_HALF_THICKNESS = RAMP_THICKNESS / 2.0

if abs(BASE_RAMP_ROTATION[0] + 1.0) > 1e-4 or any(
    abs(value) > 1e-4 for value in BASE_RAMP_ROTATION[1:3]
):
    raise RuntimeError(
        "La rotazione iniziale della rampa non è quella attesa: "
        "asse (-1, 0, 0). Controlla la seconda Pose di DEF GND."
    )

BASE_RAMP_ANGLE_RAD = float(BASE_RAMP_ROTATION[3])
BASE_RAMP_ANGLE_DEG = math.degrees(BASE_RAMP_ANGLE_RAD)

# Il robot parte prima del bordo a Y negativo e avanza verso Y positivo.
# Conserviamo fisso il bordo d'ingresso (centro del bordo superiore),
# ricalcolando translation Y/Z per ogni inclinazione.
BASE_CENTER_X, BASE_CENTER_Y, BASE_CENTER_Z = BASE_RAMP_TRANSLATION
ENTRY_EDGE_Y = (
    BASE_CENTER_Y
    - math.cos(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_Y
    + math.sin(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_THICKNESS
)
ENTRY_EDGE_Z = (
    BASE_CENTER_Z
    + math.sin(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_Y
    + math.cos(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_THICKNESS
)

# La rampa scende lungo Y positivo. L'angolo del campo Rotation è positivo
# attorno all'asse X negativo; la pendenza firmata osservata è quindi negativa.
SLOPE_LEVELS_DEG = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
CURRICULUM_WARMUP_DEG = (
    [0.0] * 4
    + [2.0] * 4
    + [4.0] * 4
    + [6.0] * 4
    + [8.0] * 4
    + [10.0] * 4
)
MAX_SLOPE_OBS_RAD = math.radians(15.0)

# Impronta corrente della rampa: aggiornata quando cambia l'angolo.
current_ramp_angle_rad = BASE_RAMP_ANGLE_RAD
current_ramp_slope_deg = -BASE_RAMP_ANGLE_DEG
current_ramp_center_x = BASE_CENTER_X
current_ramp_center_y = BASE_CENTER_Y
current_ramp_center_z = BASE_CENTER_Z
RAMP_X_MIN = BASE_CENTER_X - RAMP_SIZE_X / 2.0
RAMP_X_MAX = BASE_CENTER_X + RAMP_SIZE_X / 2.0
RAMP_Y_MIN = BASE_CENTER_Y - (
    math.cos(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_Y
    + math.sin(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_THICKNESS
)
RAMP_Y_MAX = BASE_CENTER_Y + (
    math.cos(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_Y
    + math.sin(BASE_RAMP_ANGLE_RAD) * RAMP_HALF_THICKNESS
)

active_frequency = DEFAULT_FREQUENCY
active_body_amplitude = DEFAULT_BODY_AMPLITUDE
fixed_cpg_mode = False
aquatic_parameter_mode = False
cpg_initial_phase_offset_rad = 0.0
# Modalita' acquatica: gli arti vengono mantenuti ripiegati usando il loro
# asse originale motor_leg (asse locale -Y), lo stesso usato per la camminata.
# La rotazione statica di +/-90 gradi porta l'arto dalla posizione verticale
# verso l'asse longitudinale del tronco. L'asse aggiuntivo motor_fold del vecchio
# mondo pieghevole, se presente, resta bloccato a zero e NON viene usato per piegare.
aquatic_legs_locked = False
aquatic_leg_hold_angles_rad = [0.0, 0.0, 0.0, 0.0]
# Angoli di ripiegamento applicati a motor_leg (non a motor_fold).
# I segni alternati tengono conto della geometria speculare delle quattro zampe.
aquatic_fold_angles_rad = [0.0, 0.0, 0.0, 0.0]
# Coordinate assiali degli assi dei sei motori body, ricavate dalla gerarchia
# HingeJoint/anchor del mondo Base Nodes usato nel progetto (metri, head->tail).
# Il collegamento rigido tra SEGMENT_3 e SEGMENT_PELVIS crea un intervallo piu' ampio.
BODY_MOTOR_AXIAL_POSITIONS_M = [0.000, 0.095, 0.190, 0.364, 0.459, 0.554]
BODY_ACTIVE_SPAN_M = BODY_MOTOR_AXIAL_POSITIONS_M[-1] - BODY_MOTOR_AXIAL_POSITIONS_M[0]
BODY_PHASE_OFFSETS_RAD = [i * BODY_PHASE_SHIFT for i in range(6)]
cpg_wave_number = None
cpg_phase_profile = "uniform"

# Modalita' ibrida CPG terra-acqua. Il blending avviene senza resettare gli
# oscillatori: si interpolano frequenza, ampiezza, profilo di fase assiale e
# posizione degli arti in base ai Solid il cui centro ricade nel volume Fluid.
hybrid_mode = False
hybrid_blend = 0.0
hybrid_target_blend = 0.0
hybrid_immersion_count = 0
hybrid_immersion_fraction = 0.0
hybrid_water_latched = False
hybrid_exit_no_immersion_s = 0.0
hybrid_mode_label = "LAND"
hybrid_transition_ready = False
hybrid_on_ramp = True
hybrid_ramp_clearance_m = float("nan")
hybrid_transition_tau_s = 1.5
hybrid_enter_centers = 3
hybrid_start_centers = 2
hybrid_full_centers = 8
hybrid_exit_centers = 1
HYBRID_EXIT_CONFIRM_S = 0.75
hybrid_aquatic_frequency = 1.0
hybrid_aquatic_body_amplitude = math.radians(30.0)
hybrid_aquatic_wave_number = 0.5
# Transizione degli arti per perdita di appoggio, separata dal blending del tronco.
hybrid_sensor_step_counter = 0
hybrid_front_contact_points = 0
hybrid_rear_contact_points = 0
hybrid_front_no_contact_s = 0.0
hybrid_rear_no_contact_s = 0.0
hybrid_front_fold_latched = False
hybrid_rear_fold_latched = False
hybrid_leg_fold_blend = [0.0, 0.0, 0.0, 0.0]
hybrid_contact_counts = {
    "SOLID_LEG_1": 0, "SOLID_LEG_2": 0,
    "SOLID_LEG_3": 0, "SOLID_LEG_4": 0,
}
hybrid_contact_tracking_valid = False
hybrid_contact_tracking_error = ""
hybrid_root_contact_points = 0
hybrid_unmapped_contact_points = 0
hybrid_front_contact_seen = False
hybrid_rear_contact_seen = False
hybrid_front_contact_history = []  # 0/1: presenza di appoggio nella finestra mobile
hybrid_rear_contact_history = []
hybrid_front_no_contact_fraction = 0.0
hybrid_rear_no_contact_fraction = 0.0
hybrid_forward_history = []  # (tempo, Y) campionati insieme ai sensori ibridi
hybrid_forward_progress_window_m = 0.0
hybrid_forward_window_duration_s = 0.0
hybrid_rear_stall_fold_triggered = False
hybrid_rear_fold_reason = ""
hybrid_land_phase_offsets_rad = [i * BODY_PHASE_SHIFT for i in range(6)]
hybrid_aquatic_phase_offsets_rad = [
    2.0 * math.pi * hybrid_aquatic_wave_number *
    ((position - BODY_MOTOR_AXIAL_POSITIONS_M[0]) / BODY_ACTIVE_SPAN_M)
    for position in BODY_MOTOR_AXIAL_POSITIONS_M
]
# Controllo direzionale acquatico: correzione della deriva laterale del COM.
# I valori sono volutamente piccoli: il bias e' applicato a ciascun giunto body.
AQUATIC_STEERING_KP_RAD_PER_M = 0.030
AQUATIC_STEERING_KD_RAD_PER_M_S = 0.32
AQUATIC_STEERING_MAX_BIAS_RAD = 0.030
AQUATIC_STEERING_POSITION_FILTER_TAU_S = 0.50
AQUATIC_STEERING_VELOCITY_FILTER_TAU_S = 0.35
AQUATIC_STEERING_BIAS_FILTER_TAU_S = 0.80

# Segno iniziale da verificare sperimentalmente: +1.0.
# Se la deriva X aumenta rispetto a V9, impostare -1.0.
AQUATIC_STEERING_SIGN = -1.0

# V24: avviamento graduale delle uscite CPG in modalita' ibrida.
HYBRID_CPG_STARTUP_RAMP_S = 1.5
HYBRID_CPG_STARTUP_REFERENCE_PHASE_RAD = math.pi / 2.0

print("========== CONFIGURAZIONE CONTROLLER ATTIVA ==========", flush=True)
print("TAU ANTERIORI:", HYBRID_LEG_FOLD_TAU_S, flush=True)
print("TAU POSTERIORI:", HYBRID_REAR_LEG_FOLD_TAU_S, flush=True)
print("FINESTRA STALLO:", HYBRID_REAR_STALL_WINDOW_S, flush=True)
print("SOGLIA STALLO:", HYBRID_REAR_STALL_MIN_PROGRESS_M, flush=True)
print("STERZO ACQUATICO:", AQUATIC_STEERING_SIGN, flush=True)
print("TRIGGER ANTERIORI: >= 4 campioni", flush=True)
print("======================================================", flush=True)

aquatic_steering_enabled = True
aquatic_steering_active = False
aquatic_steering_target_x_m = None
aquatic_steering_filtered_x_m = None
aquatic_steering_filtered_vx_m_s = 0.0
aquatic_steering_error_m = 0.0
aquatic_steering_bias_rad = 0.0
episode_max_tilt = 0.0
episode_initial_position = list(node.getPosition())
episode_initial_com_position = get_center_of_mass_position()
episode_actions = 0
episode_max_lateral = 0.0
episode_current_com_position = list(initial_com_position)
episode_com_lateral_velocity_m_s = 0.0
record_contact_telemetry = False
curriculum_episode_index = 0
current_start_lateral_offset_m = 0.0
current_start_position_override = None
record_solid_contact_detail = False
BASE_ROBOT_POSITION = list(node.getPosition())
MAX_TEST_START_OFFSET_M = 0.60

# Perturbazione laterale di prova: breve impulso applicato al corpo del robot.
# Il valore della forza viene scelto dal valutatore; per sicurezza e' limitato.
DEFAULT_PERTURBATION_AT_S = 5.0
PERTURBATION_DURATION_S = 0.10
MAX_PERTURBATION_FORCE_N = 0.15
perturb_force_n = 0.0
perturbation_at_s = DEFAULT_PERTURBATION_AT_S
episode_elapsed_s = 0.0
record_episode_trajectory = False
perturbation_started = False
perturbation_force_steps = 0
perturbation_start_lateral_offset_m = None
perturbation_started_at_s = None
perturbation_phase_rad = None


def choose_training_slope_deg():
    """Curriculum: 4 episodi per livello, poi rotazione bilanciata dei 4 livelli."""
    global curriculum_episode_index

    index = curriculum_episode_index
    curriculum_episode_index += 1

    if index < len(CURRICULUM_WARMUP_DEG):
        return CURRICULUM_WARMUP_DEG[index]

    mixed_index = (index - len(CURRICULUM_WARMUP_DEG)) % len(SLOPE_LEVELS_DEG)
    return SLOPE_LEVELS_DEG[mixed_index]


def configure_ramp(slope_deg):
    """Imposta la rampa e mantiene fisso il bordo di raccordo a Y globale negativo."""
    global current_ramp_angle_rad
    global current_ramp_slope_deg
    global current_ramp_center_y
    global current_ramp_center_z
    global RAMP_Y_MIN, RAMP_Y_MAX

    slope_deg = float(slope_deg)
    # Per gli esperimenti di limite geometrico consentiamo una scansione
    # continua fino a 20 gradi. Il curriculum di training resta invariato.
    if not math.isfinite(slope_deg) or not 0.0 <= slope_deg <= 20.0:
        raise ValueError(
            f"Pendenza di test non ammessa: {slope_deg}. Intervallo consentito: 0-20 gradi."
        )

    angle = math.radians(max(0.0, slope_deg))

    # Riconverte la posizione del centro del Box mantenendo fisso il bordo
    # d'ingresso: local Y = -RAMP_HALF_Y, local Z = +RAMP_HALF_THICKNESS.
    center_y = (
        ENTRY_EDGE_Y
        + math.cos(angle) * RAMP_HALF_Y
        - math.sin(angle) * RAMP_HALF_THICKNESS
    )
    center_z = (
        ENTRY_EDGE_Z
        - math.sin(angle) * RAMP_HALF_Y
        - math.cos(angle) * RAMP_HALF_THICKNESS
    )

    RAMP_ROTATION_FIELD.setSFRotation([
        BASE_RAMP_ROTATION[0],
        BASE_RAMP_ROTATION[1],
        BASE_RAMP_ROTATION[2],
        angle,
    ])
    RAMP_TRANSLATION_FIELD.setSFVec3f([
        BASE_CENTER_X,
        center_y,
        center_z,
    ])

    current_ramp_angle_rad = angle
    current_ramp_slope_deg = -slope_deg
    current_ramp_center_y = center_y
    current_ramp_center_z = center_z

    projected_half_y = (
        math.cos(angle) * RAMP_HALF_Y
        + math.sin(angle) * RAMP_HALF_THICKNESS
    )
    RAMP_Y_MIN = center_y - projected_half_y
    RAMP_Y_MAX = center_y + projected_half_y

    # Aggiorna la fisica dopo aver modificato i campi della Pose statica.
    robot.simulationResetPhysics()
    if robot.step(timestep) == -1:
        return False

    print(
        "RAMPA EPISODIO:",
        f"pendenza {current_ramp_slope_deg:.2f}°",
        f"rotation angle {angle:.5f} rad",
        f"translation Y/Z ({center_y:.5f}, {center_z:.5f})",
        f"impronta Y [{RAMP_Y_MIN:.4f}, {RAMP_Y_MAX:.4f}]",
    )
    return True


# =========================================================
# 4. FUNZIONI DI SUPPORTO
# =========================================================

def clamp(value, low, high):
    return max(low, min(high, value))


def decode_action(action):
    if len(action) != 3:
        raise ValueError("L'azione PPO V8 deve contenere esattamente 3 valori.")

    parameters = []
    for value, (low, high) in zip(action, ACTION_BOUNDS):
        value = clamp(float(value), -1.0, 1.0)
        parameter = low + ((value + 1.0) / 2.0) * (high - low)
        parameters.append(parameter)
    return parameters


def normalized_parameter(value, low, high):
    return 2.0 * (value - low) / (high - low) - 1.0


def get_tilt_angle():
    orientation = node.getOrientation()
    vertical_component = clamp(orientation[8], -1.0, 1.0)
    return math.degrees(math.acos(vertical_component))


def get_surface_info(position):
    """Restituisce pendenza e appartenenza all'impronta della seconda Pose."""
    x, y = float(position[0]), float(position[1])
    on_ramp = (
        RAMP_X_MIN <= x <= RAMP_X_MAX
        and RAMP_Y_MIN <= y <= RAMP_Y_MAX
    )
    slope_rad = -current_ramp_angle_rad if on_ramp else 0.0
    return slope_rad, on_ramp


# =========================================================
# 5. OSCILLATORI DI HOPF
# =========================================================

def reset_cpg(global_phase_offset_rad=0.0):
    global body_x, body_y, leg_x, leg_y

    phase_offset = float(global_phase_offset_rad)
    # V26: fase canonica applicata nel reset, quando i motori sono a zero.
    if hybrid_mode:
        phase_offset = HYBRID_CPG_STARTUP_REFERENCE_PHASE_RAD
    body_phases = [phase_offset - offset for offset in BODY_PHASE_OFFSETS_RAD]
    leg_phases = [
        phase_offset, phase_offset + math.pi,
        phase_offset + math.pi, phase_offset
    ]

    body_x = [math.cos(p) for p in body_phases]
    body_y = [math.sin(p) for p in body_phases]
    leg_x = [math.cos(p) for p in leg_phases]
    leg_y = [math.sin(p) for p in leg_phases]


def hopf_update(x, y, omega, phase_error):
    radius_squared = x * x + y * y
    dx = alpha * (1.0 - radius_squared) * x
    dy = alpha * (1.0 - radius_squared) * y
    dx -= omega * y
    dy += omega * x
    dx -= coupling * math.sin(phase_error) * y
    dy += coupling * math.sin(phase_error) * x
    return x + dx * dt, y + dy * dt


def update_hybrid_transition():
    """Blending del tronco per immersione; arti ripiegati solo dopo perdita d'appoggio.

    Sensori geometrici e contatti sono aggiornati ogni 80 ms. Il filtro del
    blending e delle posture viene invece eseguito a ogni timestep fisico.
    Le zampe anteriori e posteriori vengono raccolte separatamente: prima le
    anteriori quando entrambe perdono appoggio in acqua, poi le posteriori.
    """
    global hybrid_exit_no_immersion_s
    global hybrid_blend, hybrid_target_blend
    global hybrid_immersion_count, hybrid_immersion_fraction
    global hybrid_water_latched, hybrid_mode_label
    global active_frequency, active_body_amplitude
    global BODY_PHASE_OFFSETS_RAD, BODY_PHASE_SHIFT
    global hybrid_transition_ready, hybrid_on_ramp, hybrid_ramp_clearance_m
    global hybrid_sensor_step_counter, hybrid_front_contact_points, hybrid_rear_contact_points
    global hybrid_front_no_contact_s, hybrid_rear_no_contact_s
    global hybrid_front_fold_latched, hybrid_rear_fold_latched, hybrid_leg_fold_blend
    global hybrid_contact_counts, hybrid_contact_tracking_valid, hybrid_contact_tracking_error
    global hybrid_root_contact_points, hybrid_unmapped_contact_points
    global hybrid_front_contact_seen, hybrid_rear_contact_seen
    global hybrid_front_contact_history, hybrid_rear_contact_history
    global hybrid_front_no_contact_fraction, hybrid_rear_no_contact_fraction
    global hybrid_forward_history, hybrid_forward_progress_window_m, hybrid_forward_window_duration_s
    global hybrid_rear_stall_fold_triggered, hybrid_rear_fold_reason

    if not hybrid_mode:
        return

    position = [float(v) for v in node.getPosition()]
    _, hybrid_on_ramp = get_surface_info(position)
    hybrid_ramp_clearance_m = float(position[1] - RAMP_Y_MAX)

    # Le 16 posizioni Solid e i contatti dei 4 arti non vengono interrogati
    # a ogni step (4 ms), ma ogni 80 ms: il dato resta sufficientemente rapido
    # per il controllo e riduce le chiamate Supervisor di circa 20 volte.
    hybrid_sensor_step_counter += 1
    if hybrid_sensor_step_counter >= HYBRID_SENSOR_EVERY_STEPS:
        hybrid_sensor_step_counter = 0
        # Finestra di progresso lungo Y: distingue contatto residuo da appoggio
        # che produce effettivamente avanzamento. Campionamento ogni 100 ms.
        sample_time = float(episode_elapsed_s)
        hybrid_forward_history.append((sample_time, float(position[1])))
        while (len(hybrid_forward_history) > 2 and
               sample_time - hybrid_forward_history[0][0] > HYBRID_REAR_STALL_WINDOW_S):
            hybrid_forward_history.pop(0)
        if len(hybrid_forward_history) >= 2:
            hybrid_forward_window_duration_s = (
                hybrid_forward_history[-1][0] - hybrid_forward_history[0][0]
            )
            if hybrid_forward_window_duration_s >= HYBRID_REAR_STALL_WINDOW_S * 0.80:
                hybrid_forward_progress_window_m = (
                    hybrid_forward_history[-1][1] - hybrid_forward_history[0][1]
                )
            else:
                hybrid_forward_progress_window_m = 0.0
        else:
            hybrid_forward_window_duration_s = 0.0
            hybrid_forward_progress_window_m = 0.0

        immersed_names = get_solid_centers_inside_water()
        hybrid_immersion_count = len(immersed_names)
        total_solids = max(1, len(SOLID_DEFINITIONS))
        hybrid_immersion_fraction = hybrid_immersion_count / float(total_solids)

        try:
            hybrid_contact_counts = get_limb_contact_counts()
            hybrid_contact_tracking_valid = True
            hybrid_contact_tracking_error = ""
        except Exception as exc:
            # Fail-safe: un errore del sensore NON viene interpretato come
            # perdita di appoggio. Gli arti restano attivi finché il dato non è valido.
            hybrid_contact_tracking_valid = False
            hybrid_contact_tracking_error = str(exc)
            hybrid_contact_counts = {name: -1 for name in LIMB_CONTACT_SOLID_NAMES}
            hybrid_root_contact_points = -1
            hybrid_unmapped_contact_points = -1

        if hybrid_contact_tracking_valid:
            hybrid_front_contact_points = (
                hybrid_contact_counts["SOLID_LEG_1"] + hybrid_contact_counts["SOLID_LEG_2"]
            )
            hybrid_rear_contact_points = (
                hybrid_contact_counts["SOLID_LEG_3"] + hybrid_contact_counts["SOLID_LEG_4"]
            )
        else:
            hybrid_front_contact_points = -1
            hybrid_rear_contact_points = -1

        # Finestra mobile dei contatti: evita che una singola fase di swing
        # azzeri il timer, ma riconosce una perdita di appoggio persistente.
        # Gli arti possono essere raccolti anche se non e' stato osservato un
        # contatto precedente: in acqua conta l'assenza prolungata di supporto.
        if hybrid_contact_tracking_valid:
            if hybrid_front_contact_points > 0:
                hybrid_front_contact_seen = True
            if hybrid_rear_contact_points > 0:
                hybrid_rear_contact_seen = True

            # La finestra anteriore parte solo quando il robot entra nel fluido;
            # quella posteriore parte quando almeno 8 centri sono immersi.
            if hybrid_immersion_count >= hybrid_enter_centers:
                hybrid_front_contact_history.append(1 if hybrid_front_contact_points > 0 else 0)
                if len(hybrid_front_contact_history) > HYBRID_CONTACT_HISTORY_SAMPLES:
                    hybrid_front_contact_history.pop(0)
                if hybrid_front_contact_history:
                    hybrid_front_no_contact_fraction = 1.0 - (
                        sum(hybrid_front_contact_history) / len(hybrid_front_contact_history)
                    )
            else:
                hybrid_front_contact_history.clear()
                hybrid_front_no_contact_fraction = 0.0

            if hybrid_immersion_count >= HYBRID_REAR_FOLD_MIN_IMMERSED_CENTERS:
                hybrid_rear_contact_history.append(1 if hybrid_rear_contact_points > 0 else 0)
                if len(hybrid_rear_contact_history) > HYBRID_CONTACT_HISTORY_SAMPLES:
                    hybrid_rear_contact_history.pop(0)
                if hybrid_rear_contact_history:
                    hybrid_rear_no_contact_fraction = 1.0 - (
                        sum(hybrid_rear_contact_history) / len(hybrid_rear_contact_history)
                    )
            else:
                hybrid_rear_contact_history.clear()
                hybrid_rear_no_contact_fraction = 0.0

            # Le anteriori si raccolgono quando sono immerse e restano senza
            # supporto in almeno il 75% degli ultimi 0.8 s.
            if (
                hybrid_immersion_count >= hybrid_enter_centers
                and len(hybrid_front_contact_history) >= 3
                and hybrid_front_no_contact_fraction >= HYBRID_FRONT_NO_CONTACT_RATIO
            ):
                hybrid_front_fold_latched = True

            # Le posteriori continuano a spingere piu' a lungo: si raccolgono
            # solo con almeno 8 centri immersi e perdita persistente di appoggio.
            if (
                hybrid_front_fold_latched
                and hybrid_leg_fold_blend[0] >= HYBRID_REAR_STALL_MIN_FRONT_FOLD
                and hybrid_immersion_count >= HYBRID_REAR_FOLD_MIN_IMMERSED_CENTERS
                and len(hybrid_rear_contact_history) >= 6
                and hybrid_rear_no_contact_fraction >= HYBRID_REAR_NO_CONTACT_RATIO
            ):
                hybrid_rear_fold_latched = True
                if not hybrid_rear_fold_reason:
                    hybrid_rear_fold_reason = "perdita_persistente_contatto_posteriore"

            # Nuovo criterio V7: se le anteriori sono già raccolte, il tronco è
            # quasi in modalità acquatica e le posteriori continuano a fare
            # contatto ma non producono avanzamento per 3 s, il contatto è
            # considerato inefficace (trascinamento/appoggio senza spinta).
            # In tal caso si raccolgono gradualmente anche le posteriori.
            # V18: attivazione posteriore direttamente in sequenza alle anteriori
            rear_follow_ready = (
                not hybrid_rear_fold_latched
                and hybrid_front_fold_latched
                and hybrid_leg_fold_blend[0] >= HYBRID_REAR_STALL_MIN_FRONT_FOLD
                and hybrid_immersion_count >= HYBRID_REAR_FOLD_MIN_IMMERSED_CENTERS
            )
            if rear_follow_ready:
                hybrid_rear_fold_latched = True
                hybrid_rear_fold_reason = "sequenza_anteriore_posteriore"

            rear_stall_ready = (
                not hybrid_rear_fold_latched
                and hybrid_front_fold_latched
                and hybrid_leg_fold_blend[0] >= HYBRID_REAR_STALL_MIN_FRONT_FOLD
                and hybrid_blend >= HYBRID_REAR_STALL_MIN_BLEND
                and hybrid_immersion_count >= HYBRID_REAR_STALL_MIN_IMMERSED_CENTERS
                and hybrid_rear_contact_points > 0
                and hybrid_forward_window_duration_s >= HYBRID_REAR_STALL_WINDOW_S * 0.80
                and hybrid_forward_progress_window_m <= HYBRID_REAR_STALL_MIN_PROGRESS_M
            )
            if rear_stall_ready:
                hybrid_rear_fold_latched = True
                hybrid_rear_stall_fold_triggered = True
                hybrid_rear_fold_reason = "contatto_posteriore_persistente_ma_avanzamento_insufficiente"
        else:
            # Dato non valido: non dedurre mai una perdita di appoggio.
            hybrid_front_no_contact_fraction = 0.0
            hybrid_rear_no_contact_fraction = 0.0

        # Isteresi sullo stato acqua per evitare commutazioni in prossimita'
        # della superficie del fluido.
        if not hybrid_water_latched:
            if hybrid_immersion_count >= hybrid_enter_centers:
                hybrid_water_latched = True
                hybrid_exit_no_immersion_s = 0.0
        elif hybrid_immersion_count <= hybrid_exit_centers:
            hybrid_exit_no_immersion_s += dt
            if hybrid_exit_no_immersion_s >= HYBRID_EXIT_CONFIRM_S:
                hybrid_water_latched = False
                hybrid_exit_no_immersion_s = 0.0
                hybrid_front_fold_latched = False
                hybrid_rear_fold_latched = False
                hybrid_front_no_contact_s = 0.0
                hybrid_rear_no_contact_s = 0.0
                hybrid_front_contact_seen = False
                hybrid_rear_contact_seen = False
                hybrid_front_contact_history.clear()
                hybrid_rear_contact_history.clear()
                hybrid_front_no_contact_fraction = 0.0
                hybrid_rear_no_contact_fraction = 0.0
                hybrid_forward_history.clear()
                hybrid_forward_progress_window_m = 0.0
                hybrid_forward_window_duration_s = 0.0
                hybrid_rear_stall_fold_triggered = False
                hybrid_rear_fold_reason = ""
                hybrid_target_blend = 0.0
        else:
            hybrid_exit_no_immersion_s = 0.0

    if hybrid_water_latched:
        progress = (hybrid_immersion_count - hybrid_start_centers) / float(
            max(1, hybrid_full_centers - hybrid_start_centers)
        )
        progress = clamp(progress, 0.0, 1.0)
        candidate_target = progress * progress * (3.0 - 2.0 * progress)
        hybrid_target_blend = max(hybrid_target_blend, candidate_target)
    else:
        hybrid_target_blend = 0.0
    hybrid_transition_ready = bool(hybrid_water_latched)

    # Filtro del tronco aggiornato a ogni timestep fisico.
    tau = max(0.20, float(hybrid_transition_tau_s))
    blend_alpha = 1.0 - math.exp(-dt / tau)
    hybrid_blend += blend_alpha * (hybrid_target_blend - hybrid_blend)
    hybrid_blend = clamp(hybrid_blend, 0.0, 1.0)

    active_frequency = (
        (1.0 - hybrid_blend) * DEFAULT_FREQUENCY
        + hybrid_blend * hybrid_aquatic_frequency
    )
    active_body_amplitude = (
        (1.0 - hybrid_blend) * DEFAULT_BODY_AMPLITUDE
        + hybrid_blend * hybrid_aquatic_body_amplitude
    )

    BODY_PHASE_OFFSETS_RAD = [
        (1.0 - hybrid_blend) * land + hybrid_blend * water
        for land, water in zip(
            hybrid_land_phase_offsets_rad, hybrid_aquatic_phase_offsets_rad
        )
    ]
    BODY_PHASE_SHIFT = BODY_PHASE_OFFSETS_RAD[1] - BODY_PHASE_OFFSETS_RAD[0]

    # Ripiegamento indipendente per coppia: le anteriori si raccolgono solo
    # dopo perdita prolungata dell'appoggio anteriore; le posteriori continuano
    # a spingere finche' rilevano contatto con la rampa.
    fold_targets = [
        1.0 if hybrid_front_fold_latched else 0.0,
        1.0 if hybrid_front_fold_latched else 0.0,
        1.0 if hybrid_rear_fold_latched else 0.0,
        1.0 if hybrid_rear_fold_latched else 0.0,
    ]

    for i in range(4):
        fold_tau = (
            HYBRID_LEG_FOLD_TAU_S
            if i < 2
            else HYBRID_REAR_LEG_FOLD_TAU_S
        )
        fold_alpha = 1.0 - math.exp(-dt / fold_tau)
        hybrid_leg_fold_blend[i] += fold_alpha * (fold_targets[i] - hybrid_leg_fold_blend[i])
        hybrid_leg_fold_blend[i] = clamp(hybrid_leg_fold_blend[i], 0.0, 1.0)

    all_legs_folded = all(value >= 0.95 for value in hybrid_leg_fold_blend)
    if hybrid_blend < 0.05 and not any(hybrid_leg_fold_blend):
        hybrid_mode_label = "LAND"
    elif hybrid_blend >= 0.95 and all_legs_folded:
        hybrid_mode_label = "AQUATIC"
    else:
        hybrid_mode_label = "TRANSITION"

def update_aquatic_steering(com_position, raw_lateral_velocity):
    """Corregge la deriva laterale del COM solo nel nuoto a regime."""
    global aquatic_steering_active
    global aquatic_steering_target_x_m, aquatic_steering_filtered_x_m
    global aquatic_steering_filtered_vx_m_s, aquatic_steering_error_m
    global aquatic_steering_bias_rad

    aquatic_ready = (
        hybrid_mode
        and aquatic_steering_enabled
        and hybrid_mode_label == "AQUATIC"
        and hybrid_blend >= 0.95
        and all(value >= 0.95 for value in hybrid_leg_fold_blend)
    )

    bias_alpha = 1.0 - math.exp(-dt / AQUATIC_STEERING_BIAS_FILTER_TAU_S)

    if not aquatic_ready:
        aquatic_steering_active = False
        aquatic_steering_bias_rad += bias_alpha * (0.0 - aquatic_steering_bias_rad)
        aquatic_steering_target_x_m = None
        aquatic_steering_filtered_x_m = None
        aquatic_steering_filtered_vx_m_s = 0.0
        aquatic_steering_error_m = 0.0
        return

    com_x = float(com_position[0])
    raw_vx = float(raw_lateral_velocity)

    # All'ingresso in AQUATIC si memorizza la corsia laterale di riferimento.
    # In questo modo la deriva terrestre/transitoria non viene "inseguita".
    if aquatic_steering_target_x_m is None:
        aquatic_steering_target_x_m = com_x
        aquatic_steering_filtered_x_m = com_x
        aquatic_steering_filtered_vx_m_s = raw_vx
    else:
        pos_alpha = 1.0 - math.exp(
            -dt / AQUATIC_STEERING_POSITION_FILTER_TAU_S
        )
        vel_alpha = 1.0 - math.exp(
            -dt / AQUATIC_STEERING_VELOCITY_FILTER_TAU_S
        )
        aquatic_steering_filtered_x_m += pos_alpha * (
            com_x - aquatic_steering_filtered_x_m
        )
        aquatic_steering_filtered_vx_m_s += vel_alpha * (
            raw_vx - aquatic_steering_filtered_vx_m_s
        )

    aquatic_steering_error_m = (
        aquatic_steering_filtered_x_m - aquatic_steering_target_x_m
    )

    # PD laterale: errore di posizione + velocita' laterale.
    # Il segno viene lasciato esplicito per poter invertire la risposta
    # dopo il primo confronto controllato con il pilot V9.
    requested_bias = AQUATIC_STEERING_SIGN * (
        AQUATIC_STEERING_KP_RAD_PER_M * aquatic_steering_error_m
        + AQUATIC_STEERING_KD_RAD_PER_M_S * aquatic_steering_filtered_vx_m_s
    )
    requested_bias = clamp(
        requested_bias,
        -AQUATIC_STEERING_MAX_BIAS_RAD,
        AQUATIC_STEERING_MAX_BIAS_RAD,
    )

    aquatic_steering_bias_rad += bias_alpha * (
        requested_bias - aquatic_steering_bias_rad
    )
    aquatic_steering_active = True

def update_cpg(frequency, body_amplitude):
    # V26: gli oscillatori partono gia' dalla fase canonica.
    # Si mantiene il soft-start senza ruotare le fasi durante il movimento.
    if hybrid_mode:
        startup_progress = clamp(
            float(episode_elapsed_s) / HYBRID_CPG_STARTUP_RAMP_S,
            0.0, 1.0
        )
        startup_scale = (
            startup_progress * startup_progress
            * (3.0 - 2.0 * startup_progress)
        )
    else:
        startup_scale = 1.0

    omega = 2.0 * math.pi * frequency
    old_body_x = body_x[:]
    old_body_y = body_y[:]

    # MODIFICA V10:
    # Bias direzionale applicato soltanto durante il nuoto acquatico.
    steering_bias = (
        aquatic_steering_bias_rad
        if hybrid_mode and aquatic_steering_active
        else 0.0
    )

    for i in range(6):
        if i == 0:
            error = 0.0
        else:
            previous_phase = math.atan2(
                old_body_y[i - 1], old_body_x[i - 1]
            )
            current_phase = math.atan2(
                old_body_y[i], old_body_x[i]
            )

            phase_increment = (
                BODY_PHASE_OFFSETS_RAD[i]
                - BODY_PHASE_OFFSETS_RAD[i - 1]
            )

            target_phase = previous_phase - phase_increment
            error = target_phase - current_phase

        body_x[i], body_y[i] = hopf_update(
            old_body_x[i],
            old_body_y[i],
            omega,
            error
        )

        # Oscillazione CPG originale + eventuale correzione direzionale.
        body_motors[i].setPosition(
            body_amplitude * startup_scale * body_x[i] + steering_bias + startup_scale * v9_bias
        )

    if aquatic_legs_locked:
        # In nuoto le uscite oscillanti delle zampe sono arrestate.
        # Il ripiegamento avviene sull'asse motor_leg originale.
        for i in range(4):
            leg_motors[i].setPosition(
                aquatic_fold_angles_rad[i]
            )

            if fold_motors[i] is not None:
                fold_motors[i].setPosition(0.0)

    else:
        for motor in fold_motors:
            if motor is not None:
                motor.setPosition(0.0)

        trunk_phase = math.atan2(body_y[0], body_x[0])

        old_leg_x = leg_x[:]
        old_leg_y = leg_y[:]

        for i in range(4):
            current_phase = math.atan2(
                old_leg_y[i], old_leg_x[i]
            )

            offset = 0.0 if i in (0, 3) else LEG_PHASE_OFFSET
            target_phase = trunk_phase + offset
            error = target_phase - current_phase

            leg_x[i], leg_y[i] = hopf_update(
                old_leg_x[i],
                old_leg_y[i],
                omega,
                error
            )

            terrestrial_leg_target = LEG_AMPLITUDE * startup_scale * leg_x[i]

            if hybrid_mode:
                fold_blend = hybrid_leg_fold_blend[i]

                leg_target = (
                    (1.0 - fold_blend) * terrestrial_leg_target
                    + fold_blend * aquatic_fold_angles_rad[i]
                )
            else:
                leg_target = terrestrial_leg_target

            leg_motors[i].setPosition(leg_target)


reset_cpg()


# =========================================================
# 6. OSSERVAZIONI E INFORMAZIONI PER GYMNASIUM
# =========================================================

def build_observation(position, vx, vy, tilt, frequency, body_amplitude):
    """15 osservazioni; le prime 8 conservano l'ordine e la scala di V7."""
    lateral_offset = position[0] - episode_initial_position[0]
    forward_progress = position[1] - episode_initial_position[1]
    surface_slope, on_ramp = get_surface_info(position)
    normalized_slope = clamp(
        surface_slope / MAX_SLOPE_OBS_RAD, -1.0, 1.0
    )

    com_lateral_offset = (
        episode_current_com_position[0] - episode_initial_com_position[0]
    )
    requested_global_slope = current_ramp_slope_deg
    trunk_phase = math.atan2(body_y[0], body_x[0])

    observation = [
        # Prime 8 feature compatibili semanticamente con V7.
        clamp(lateral_offset / 0.5, -2.0, 2.0),
        clamp(forward_progress / 2.0, -1.0, 2.0),
        clamp(vx / 0.5, -2.0, 2.0),
        clamp(vy / 0.5, -2.0, 2.0),
        clamp(tilt / 45.0, 0.0, 2.0),
        normalized_parameter(frequency, ACTION_BOUNDS[0][0], ACTION_BOUNDS[0][1]),
        normalized_parameter(body_amplitude, ACTION_BOUNDS[1][0], ACTION_BOUNDS[1][1]),
        normalized_slope,
        # Nuove informazioni cinematiche del centro di massa.
        clamp(com_lateral_offset / COM_OFFSET_SCALE_M, -2.0, 2.0),
        clamp(episode_com_lateral_velocity_m_s / COM_VELOCITY_SCALE_M_S, -2.0, 2.0),
        # Pendenza globale nota sin dall'inizio e ingresso effettivo sulla rampa.
        clamp(requested_global_slope / GLOBAL_SLOPE_LIMIT_DEG, -1.0, 0.0),
        1.0 if on_ramp else 0.0,
        normalized_parameter(LEG_AMPLITUDE, ACTION_BOUNDS[2][0], ACTION_BOUNDS[2][1]),
        math.sin(trunk_phase),
        math.cos(trunk_phase),
    ]
    observation[1] = clamp(forward_progress / 8.32,-1.,2.)
    observation[5] = clamp((frequency-1.15)/0.30,-1.,1.)
    observation[6] = clamp((body_amplitude-0.40)/0.20,-1.,1.)
    observation.extend([
        hybrid_immersion_fraction, hybrid_blend,
        min(hybrid_leg_fold_blend[:2]), min(hybrid_leg_fold_blend[2:]),
        float(hybrid_front_contact_points>0) if hybrid_contact_tracking_valid else -1.,
        float(hybrid_rear_contact_points>0) if hybrid_contact_tracking_valid else -1.,
        clamp(v9_heading/90.,-1.,1.), clamp(v9_vx/0.25,-1.,1.),
        clamp(((aquatic_steering_bias_rad if aquatic_steering_active else 0.)+v9_bias)/0.030,-1.,1.)
    ])
    if len(observation)!=24 or not all(math.isfinite(v) for v in observation):
        raise ValueError("Osservazione V9 non valida")
    return [float(value) for value in observation]


def build_info(position, vx, vy, tilt, frequency, body_amplitude):
    surface_slope, on_ramp = get_surface_info(position)
    com_lateral_offset = (
        episode_current_com_position[0] - episode_initial_com_position[0]
    )
    trunk_phase = math.atan2(body_y[0], body_x[0])
    return {
        "position": list(position),
        "lateral_offset_m": position[0] - episode_initial_position[0],
        "max_lateral_offset_m": float(episode_max_lateral),
        "forward_progress_m": position[1] - episode_initial_position[1],
        "vx_m_s": vx,
        "vy_m_s": vy,
        "tilt_deg": tilt,
        "frequency": frequency,
        "body_amplitude": body_amplitude,
        "v170": True, "leg_amplitude": LEG_AMPLITUDE,
        "phase_shift": BODY_PHASE_SHIFT,
        "cpg_alpha": alpha,
        "cpg_coupling": coupling,
        "fixed_cpg_mode": bool(fixed_cpg_mode),
        "aquatic_parameter_mode": bool(aquatic_parameter_mode),
        "aquatic_legs_locked": bool(aquatic_legs_locked),
        "aquatic_leg_hold_angles_rad": [float(v) for v in aquatic_leg_hold_angles_rad],
        "aquatic_fold_angles_rad": [float(v) for v in aquatic_fold_angles_rad],
        "aquatic_fold_axis": "motor_leg axis1 (local -Y); motor_fold axis2 held at 0 if available",
        "cpg_wave_number": (None if cpg_wave_number is None else float(cpg_wave_number)),
        "body_oscillator_count": int(len(body_motors)),
        "cpg_phase_profile": str(cpg_phase_profile),
        "hybrid_mode": bool(hybrid_mode),
        "hybrid_state": str(hybrid_mode_label),
        "hybrid_blend": float(hybrid_blend),
        "hybrid_target_blend": float(hybrid_target_blend),
        "hybrid_immersion_centers": int(hybrid_immersion_count),
        "hybrid_immersion_fraction_proxy": float(hybrid_immersion_fraction),
        "hybrid_front_contact_points": int(hybrid_front_contact_points),
        "hybrid_rear_contact_points": int(hybrid_rear_contact_points),
        "hybrid_front_no_contact_s": float(hybrid_front_no_contact_s),
        "hybrid_rear_no_contact_s": float(hybrid_rear_no_contact_s),
        "hybrid_front_no_contact_fraction": float(hybrid_front_no_contact_fraction),
        "hybrid_rear_no_contact_fraction": float(hybrid_rear_no_contact_fraction),
        "hybrid_forward_progress_window_m": float(hybrid_forward_progress_window_m),
        "hybrid_forward_window_duration_s": float(hybrid_forward_window_duration_s),
        "hybrid_rear_stall_fold_triggered": bool(hybrid_rear_stall_fold_triggered),
        "hybrid_rear_fold_reason": str(hybrid_rear_fold_reason),
        "hybrid_front_contact_history_samples": int(len(hybrid_front_contact_history)),
        "hybrid_rear_contact_history_samples": int(len(hybrid_rear_contact_history)),
        "hybrid_front_fold_blend": float(max(hybrid_leg_fold_blend[0:2])),
        "hybrid_rear_fold_blend": float(max(hybrid_leg_fold_blend[2:4])),

        "hybrid_front_leg_1_fold_blend": float(hybrid_leg_fold_blend[0]),
        "hybrid_front_leg_2_fold_blend": float(hybrid_leg_fold_blend[1]),
        "hybrid_rear_leg_1_fold_blend": float(hybrid_leg_fold_blend[2]),
        "hybrid_rear_leg_2_fold_blend": float(hybrid_leg_fold_blend[3]),
        "hybrid_limb_contact_tracking": bool(LIMB_CONTACT_TRACKING_ENABLED),
        "hybrid_contact_tracking_valid": bool(hybrid_contact_tracking_valid),
        "hybrid_contact_tracking_error": str(hybrid_contact_tracking_error),
        "hybrid_root_contact_points": int(hybrid_root_contact_points),
        "hybrid_unmapped_contact_points": int(hybrid_unmapped_contact_points),
        "hybrid_front_contact_seen": bool(hybrid_front_contact_seen),
        "hybrid_rear_contact_seen": bool(hybrid_rear_contact_seen),
        "hybrid_leg_contact_counts": dict(hybrid_contact_counts),
        "hybrid_aquatic_wave_number": float(hybrid_aquatic_wave_number),
        "hybrid_transition_tau_s": float(hybrid_transition_tau_s),
        "body_phase_offsets_rad": [float(v) for v in BODY_PHASE_OFFSETS_RAD],
        "body_motor_axial_positions_m": [float(v) for v in BODY_MOTOR_AXIAL_POSITIONS_M],
        "start_position_override": (None if current_start_position_override is None else list(current_start_position_override)),
        "cpg_initial_phase_offset_rad": float(cpg_initial_phase_offset_rad),
        "cpg_effective_initial_phase_offset_rad": float(
            HYBRID_CPG_STARTUP_REFERENCE_PHASE_RAD
            if hybrid_mode else cpg_initial_phase_offset_rad
        ),
        "max_tilt_deg": float(episode_max_tilt),
        "surface_slope_rad": surface_slope,
        "surface_slope_deg": math.degrees(surface_slope),
        "ramp_setting_deg": current_ramp_slope_deg,
        "ramp_rotation_angle_rad": current_ramp_angle_rad,
        "ramp_translation": [BASE_CENTER_X, current_ramp_center_y, current_ramp_center_z],
        "ramp_entry_edge_y_m": ENTRY_EDGE_Y,
        "ramp_entry_edge_z_m": ENTRY_EDGE_Z,
        "on_ramp": on_ramp,
        "hybrid_on_ramp": bool(hybrid_on_ramp),
        "hybrid_ramp_clearance_m": float(hybrid_ramp_clearance_m),
        "hybrid_transition_ready": bool(hybrid_transition_ready),
        "requested_start_offset_m": float(current_start_lateral_offset_m),
        "episode_elapsed_s": float(episode_elapsed_s),
        "com_lateral_offset_m": float(com_lateral_offset),
        "com_lateral_velocity_m_s": float(episode_com_lateral_velocity_m_s),
        "aquatic_steering_enabled": bool(aquatic_steering_enabled),
        "aquatic_steering_active": bool(aquatic_steering_active),
        "aquatic_steering_target_x_m": (
            None if aquatic_steering_target_x_m is None
            else float(aquatic_steering_target_x_m)
        ),
        "aquatic_steering_error_m": float(aquatic_steering_error_m),
        "aquatic_steering_filtered_vx_m_s": float(
            aquatic_steering_filtered_vx_m_s
        ),
        "aquatic_steering_bias_rad": float(aquatic_steering_bias_rad),
        "com_position": [float(v) for v in episode_current_com_position],
        "trunk_phase_rad": float(trunk_phase),
        "record_contact_telemetry": bool(record_contact_telemetry),
        "contact_tracking_enabled": bool(CONTACT_TRACKING_ENABLED),
        "solid_centers_inside_water_count": int(len(get_solid_centers_inside_water())),
        "solid_centers_inside_water": list(get_solid_centers_inside_water()),
        "root_center_inside_water_box": bool(position_inside_water_volume(position)),
        "com_center_inside_water_box": bool(position_inside_water_volume(episode_current_com_position)),
        "water_volume": None if WATER_VOLUME is None else dict(WATER_VOLUME),
        "perturb_force_requested_n": float(perturb_force_n),
        "perturbation_at_s": float(perturbation_at_s),
        "perturbation_duration_s": float(PERTURBATION_DURATION_S),
        "v14_blend50": bool(v14_blend50["enabled"]),
        "v14_trigger_blend": v14_blend50["blend"],
        "v14_previous_blend": v14_blend50["previous"],
        "v14_trigger_state": v14_blend50["state"],
        "v14_force_steps": int(perturbation_force_steps),
        "v14_dt": float(dt),
        "perturbation_started": bool(perturbation_started),
        "perturbation_started_at_s": (
            None if perturbation_started_at_s is None else float(perturbation_started_at_s)
        ),
        "perturbation_phase_rad": (
            None if perturbation_phase_rad is None else float(perturbation_phase_rad)
        ),
        "perturbation_phase_deg": (
            None if perturbation_phase_rad is None else float(math.degrees(perturbation_phase_rad) % 360.0)
        ),
        "perturbation_force_steps": int(perturbation_force_steps),
        "perturbation_start_lateral_offset_m": (
            None if perturbation_start_lateral_offset_m is None else float(perturbation_start_lateral_offset_m)
        ),
    }


# =========================================================
# 7. DURATA DELLE AZIONI E DEGLI EPISODI
# =========================================================

# Il pilot ibrido viene eseguito in un unico blocco TCP: in questo modo il
# server non torna in receive_request() ogni 5 s, dove Webots resterebbe fermo
# in attesa del client. Sensori, CPG, blending e controlli di sicurezza restano
# aggiornati a ogni timestep fisico.
ACTION_DURATION = 0.20
STEPS_PER_ACTION = max(1, round(ACTION_DURATION / dt))
MAX_EPISODE_SECONDS = 100.0
MAX_EPISODE_ACTIONS = round(MAX_EPISODE_SECONDS / ACTION_DURATION)
if abs(STEPS_PER_ACTION * dt - ACTION_DURATION) > 1e-8:
    raise ValueError("Il timestep non divide 0.20 s")
v9_last = (0.,0.,0.)
v9_bias = v9_heading = v9_vx = 0.
v9_enabled = False

def v9_limits(a):
    if len(a)!=3 or not all(math.isfinite(x) and abs(x)<=1 for x in a):
        raise ValueError("Azione V9 non valida")
    return tuple(float(x) for x in a)

def v9_output(f, amp, prev, new, t, pd):
    a,b,c = [x+(y-x)*t for x,y in zip(prev,new)]
    return f+0.10*a, amp+0.03*b, clamp(pd+0.025*c,-0.030,0.030)-pd

episode_actions = 0
HYBRID_STOP_BEFORE_WALL_Y_M = 5.20
HYBRID_STOP_BEFORE_SIDE_WALL_X_ABS_M = 3.65


# =========================================================
# 8. RESET COMPLETO E SELEZIONE DELLA PENDENZA
# =========================================================

v14_blend50 = {"enabled": False, "blend": None, "state": None, "previous": None}

def reset_episode(request=None):
    if not request or request.get("v170") is not True or request.get("cpg_leg_amplitude") != 0.45 or request.get("slope_deg") not in (4,5,6,7,8,9,10): raise ValueError("Reset V17 richiesto")
    global v9_last, v9_bias, v9_enabled, v9_heading, v9_vx
    if not request or not all(request.get(k) is True for k in (
        "ppo_v9", "hybrid_mode", "fixed_cpg_parameters", "aquatic_parameter_mode")):
        raise ValueError("Usare ambiente V9 con base ibrida fissa")
    v9_last = (0.,0.,0.)
    v9_bias = v9_heading = v9_vx = 0.
    v9_enabled = True
    global episode_actions
    global episode_initial_position
    global episode_initial_com_position
    global active_frequency
    global active_body_amplitude
    global fixed_cpg_mode, aquatic_parameter_mode, cpg_initial_phase_offset_rad
    global episode_max_lateral
    global episode_max_tilt
    global episode_current_com_position, episode_com_lateral_velocity_m_s
    global record_contact_telemetry, record_solid_contact_detail
    global current_start_lateral_offset_m, current_start_position_override
    global perturb_force_n
    global alpha, coupling, LEG_AMPLITUDE, BODY_PHASE_SHIFT
    global aquatic_legs_locked, aquatic_leg_hold_angles_rad, aquatic_fold_angles_rad, cpg_wave_number
    global cpg_phase_profile, BODY_PHASE_OFFSETS_RAD
    global hybrid_mode, hybrid_blend, hybrid_target_blend
    global hybrid_immersion_count, hybrid_immersion_fraction, hybrid_water_latched
    global hybrid_mode_label, hybrid_transition_tau_s
    global hybrid_transition_ready, hybrid_on_ramp, hybrid_ramp_clearance_m
    global hybrid_enter_centers
    global hybrid_start_centers, hybrid_full_centers, hybrid_exit_centers
    global hybrid_aquatic_frequency, hybrid_aquatic_body_amplitude
    global hybrid_aquatic_wave_number, hybrid_land_phase_offsets_rad
    global hybrid_aquatic_phase_offsets_rad
    global hybrid_sensor_step_counter, hybrid_front_contact_points, hybrid_rear_contact_points
    global hybrid_front_no_contact_s, hybrid_rear_no_contact_s
    global hybrid_front_fold_latched, hybrid_rear_fold_latched, hybrid_leg_fold_blend
    global hybrid_contact_counts, hybrid_contact_tracking_valid, hybrid_contact_tracking_error
    global hybrid_root_contact_points, hybrid_unmapped_contact_points
    global hybrid_front_contact_seen, hybrid_rear_contact_seen
    global hybrid_front_contact_history, hybrid_rear_contact_history
    global hybrid_front_no_contact_fraction, hybrid_rear_no_contact_fraction
    global hybrid_forward_history, hybrid_forward_progress_window_m, hybrid_forward_window_duration_s
    global hybrid_rear_stall_fold_triggered, hybrid_rear_fold_reason
    global perturbation_at_s
    global episode_elapsed_s
    global record_episode_trajectory
    global perturbation_started
    global perturbation_force_steps
    global perturbation_start_lateral_offset_m
    global perturbation_started_at_s
    global perturbation_phase_rad
    global aquatic_steering_enabled
    global aquatic_steering_active, aquatic_steering_target_x_m
    global aquatic_steering_filtered_x_m, aquatic_steering_filtered_vx_m_s
    global aquatic_steering_error_m, aquatic_steering_bias_rad

    request = request or {}

    # RESET CONTROLLO DIREZIONALE V10
    aquatic_steering_enabled = bool(
        request.get("aquatic_steering_enabled", True)
    )
    aquatic_steering_active = False
    aquatic_steering_target_x_m = None
    aquatic_steering_filtered_x_m = None
    aquatic_steering_filtered_vx_m_s = 0.0
    aquatic_steering_error_m = 0.0
    aquatic_steering_bias_rad = 0.0

    # Modalita' a parametri fissi: usata solo dall'ottimizzatore CPG.
    # Il CPG fisso usa l’azione neutra [0, 0, 0] senza adattamenti.
    fixed_cpg_mode = bool(request.get("fixed_cpg_parameters", False))
    cpg_initial_phase_offset_rad = float(
        request.get("cpg_initial_phase_offset_rad", 0.0)
    )
    if not math.isfinite(cpg_initial_phase_offset_rad):
        raise ValueError("La fase iniziale globale del CPG deve essere finita.")
    cpg_initial_phase_offset_rad %= 2.0 * math.pi

    cpg_frequency = float(request.get("cpg_frequency", DEFAULT_FREQUENCY))
    cpg_body_amplitude = float(
        request.get("cpg_body_amplitude", DEFAULT_BODY_AMPLITUDE)
    )
    cpg_leg_amplitude = float(request.get("cpg_leg_amplitude", LEG_AMPLITUDE))
    cpg_body_phase_shift = float(request.get("cpg_body_phase_shift", BODY_PHASE_SHIFT))
    cpg_alpha = float(request.get("cpg_alpha", 10.0))
    cpg_coupling = float(request.get("cpg_coupling", 2.0))

    hybrid_mode = bool(request.get("hybrid_mode", False))
    hybrid_transition_tau_s = float(request.get("hybrid_transition_tau_s", 1.5))
    hybrid_enter_centers = int(request.get("hybrid_enter_centers", 3))
    hybrid_start_centers = int(request.get("hybrid_start_centers", 2))
    hybrid_full_centers = int(request.get("hybrid_full_centers", 8))
    hybrid_exit_centers = int(request.get("hybrid_exit_centers", 1))
    hybrid_aquatic_frequency = float(request.get("hybrid_aquatic_frequency", 1.0))
    hybrid_aquatic_body_amplitude = float(
        request.get("hybrid_aquatic_body_amplitude", math.radians(30.0))
    )
    hybrid_aquatic_wave_number = float(request.get("hybrid_aquatic_wave_number", 0.5))

    if hybrid_mode:
        hybrid_values = {
            "hybrid_transition_tau_s": (hybrid_transition_tau_s, 0.2, 10.0),
            "hybrid_aquatic_frequency": (hybrid_aquatic_frequency, 0.4, 1.8),
            "hybrid_aquatic_body_amplitude": (hybrid_aquatic_body_amplitude, 0.15, 0.55),
            "hybrid_aquatic_wave_number": (hybrid_aquatic_wave_number, 0.25, 1.5),
        }
        for name, (value, low, high) in hybrid_values.items():
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"{name} deve essere compreso tra {low} e {high}.")
        if not (1 <= hybrid_exit_centers < hybrid_start_centers < hybrid_full_centers <= len(SOLID_DEFINITIONS)):
            raise ValueError("Soglie di immersione ibride non coerenti.")
        if hybrid_enter_centers <= hybrid_exit_centers or hybrid_enter_centers > hybrid_full_centers:
            raise ValueError("hybrid_enter_centers deve essere > exit e <= full.")

    hybrid_blend = 0.0
    hybrid_target_blend = 0.0
    hybrid_immersion_count = len(get_solid_centers_inside_water()) if WATER_VOLUME is not None else 0
    hybrid_immersion_fraction = hybrid_immersion_count / float(max(1, len(SOLID_DEFINITIONS)))
    hybrid_water_latched = False
    hybrid_exit_no_immersion_s = 0.0
    hybrid_mode_label = "LAND"
    hybrid_transition_ready = False
    hybrid_sensor_step_counter = 0
    hybrid_front_contact_points = 0
    hybrid_rear_contact_points = 0
    hybrid_front_no_contact_s = 0.0
    hybrid_rear_no_contact_s = 0.0
    hybrid_front_fold_latched = False
    hybrid_rear_fold_latched = False
    hybrid_leg_fold_blend = [0.0, 0.0, 0.0, 0.0]
    hybrid_contact_counts = {name: 0 for name in LIMB_CONTACT_SOLID_NAMES}
    hybrid_contact_tracking_valid = bool(LIMB_CONTACT_TRACKING_ENABLED)
    hybrid_contact_tracking_error = ""
    hybrid_root_contact_points = 0
    hybrid_unmapped_contact_points = 0
    hybrid_front_contact_seen = False
    hybrid_rear_contact_seen = False
    hybrid_front_contact_history = []
    hybrid_rear_contact_history = []
    hybrid_front_no_contact_fraction = 0.0
    hybrid_rear_no_contact_fraction = 0.0
    hybrid_forward_history = []
    hybrid_forward_progress_window_m = 0.0
    hybrid_forward_window_duration_s = 0.0
    hybrid_rear_stall_fold_triggered = False
    hybrid_rear_fold_reason = ""
    hybrid_on_ramp = True
    hybrid_ramp_clearance_m = float(node.getPosition()[1] - RAMP_Y_MAX)

    cpg_phase_profile = str(request.get("cpg_phase_profile", "uniform")).lower()
    if cpg_phase_profile not in ("uniform", "spatial"):
        raise ValueError("cpg_phase_profile deve essere 'uniform' oppure 'spatial'.")

    cpg_wave_number_request = request.get("cpg_wave_number")
    if cpg_phase_profile == "spatial":
        if cpg_wave_number_request is None:
            raise ValueError("Il profilo spaziale richiede cpg_wave_number.")
        cpg_wave_number = float(cpg_wave_number_request)
        if not math.isfinite(cpg_wave_number) or not 0.25 <= cpg_wave_number <= 1.5:
            raise ValueError("cpg_wave_number deve essere compreso tra 0.25 e 1.5.")
        # Imposta la fase in base alla distanza reale fra gli assi motore, non
        # all'indice: il modello ha un intervallo rigido piu' ampio al bacino.
        BODY_PHASE_OFFSETS_RAD = [
            2.0 * math.pi * cpg_wave_number *
            ((position - BODY_MOTOR_AXIAL_POSITIONS_M[0]) / BODY_ACTIVE_SPAN_M)
            for position in BODY_MOTOR_AXIAL_POSITIONS_M
        ]
        # Valore scalare informativo; la fase effettiva usa l'array non uniforme.
        cpg_body_phase_shift = (BODY_PHASE_OFFSETS_RAD[1] - BODY_PHASE_OFFSETS_RAD[0])
    elif cpg_wave_number_request is not None:
        raise ValueError("cpg_wave_number e' ammesso soltanto con cpg_phase_profile='spatial'.")
    else:
        cpg_wave_number = None
        BODY_PHASE_OFFSETS_RAD = [i * cpg_body_phase_shift for i in range(len(body_motors))]

    if hybrid_mode:
        # I profili agli estremi sono ricavati dai parametri già validati del CPG terrestre
        # e dal numero d'onda acquatico scelto (k=0.5).
        hybrid_land_phase_offsets_rad = [i * cpg_body_phase_shift for i in range(len(body_motors))]
        hybrid_aquatic_phase_offsets_rad = [
            2.0 * math.pi * hybrid_aquatic_wave_number *
            ((position - BODY_MOTOR_AXIAL_POSITIONS_M[0]) / BODY_ACTIVE_SPAN_M)
            for position in BODY_MOTOR_AXIAL_POSITIONS_M
        ]
        BODY_PHASE_OFFSETS_RAD = hybrid_land_phase_offsets_rad[:]
        cpg_phase_profile = "hybrid_blend"

    aquatic_legs_locked = bool(request.get("aquatic_legs_locked", False))
    if hybrid_mode and aquatic_legs_locked:
        raise ValueError("In modalita' ibrida le zampe devono essere ripiegate per coppie in base ai contatti, non bloccate tutte all'avvio.")
    if hybrid_mode and not LIMB_CONTACT_TRACKING_ENABLED:
        raise RuntimeError("Tracking selettivo dei contatti degli arti non disponibile: transizione ibrida interrotta per sicurezza.")
    hold_angles = request.get("aquatic_leg_hold_angles_rad", [0.0, 0.0, 0.0, 0.0])
    if not isinstance(hold_angles, (list, tuple)) or len(hold_angles) != 4:
        raise ValueError("aquatic_leg_hold_angles_rad deve contenere 4 angoli.")
    aquatic_leg_hold_angles_rad = [float(v) for v in hold_angles]
    if any((not math.isfinite(v)) or abs(v) > math.pi for v in aquatic_leg_hold_angles_rad):
        raise ValueError("Gli angoli di mantenimento delle zampe devono essere finiti e compresi tra -pi e pi.")
    fold_angles = request.get("aquatic_fold_angles_rad", [0.0, 0.0, 0.0, 0.0])
    if not isinstance(fold_angles, (list, tuple)) or len(fold_angles) != 4:
        raise ValueError("aquatic_fold_angles_rad deve contenere 4 angoli.")
    aquatic_fold_angles_rad = [float(v) for v in fold_angles]
    if any((not math.isfinite(v)) or abs(v) > (math.pi / 2.0 + 1e-6) for v in aquatic_fold_angles_rad):
        raise ValueError("Gli angoli di ripiegamento su motor_leg devono essere compresi tra -90 e +90 gradi.")
    if aquatic_legs_locked:
        # Le fasi degli oscillatori degli arti non vengono piu' applicate ai motori.
        cpg_leg_amplitude = 0.0

    # Il dominio acquatico è separato dagli intervalli PPO V8 terrestri.
    # Può essere attivato soltanto in CPG fisso: non modifica il modello PPO.
    aquatic_parameter_mode = bool(request.get("aquatic_parameter_mode", False))
    if aquatic_parameter_mode and not fixed_cpg_mode:
        raise ValueError("aquatic_parameter_mode richiede fixed_cpg_parameters=True.")

    if aquatic_parameter_mode:
        cpg_parameter_bounds = {
            "cpg_frequency": (cpg_frequency, 0.40, 1.80),
            # 0.5236 rad = 30 gradi; limite prudenziale sotto i limiti meccanici del body joint.
            "cpg_body_amplitude": (cpg_body_amplitude, 0.15, 0.55),
            "cpg_leg_amplitude": (cpg_leg_amplitude, 0.00, 0.50),
            "cpg_body_phase_shift": (cpg_body_phase_shift, 0.25, 1.80),
            "cpg_alpha": (cpg_alpha, 5.0, 15.0),
            "cpg_coupling": (cpg_coupling, 0.5, 4.0),
        }
    else:
        body_amplitude_min = 0.20 if fixed_cpg_mode else ACTION_BOUNDS[1][0]
        cpg_parameter_bounds = {
            "cpg_frequency": (cpg_frequency, 1.20, 1.40),
            "cpg_body_amplitude": (cpg_body_amplitude, body_amplitude_min, 0.34 if fixed_cpg_mode else ACTION_BOUNDS[1][1]),
            "cpg_leg_amplitude": (cpg_leg_amplitude, ACTION_BOUNDS[2][0], ACTION_BOUNDS[2][1]),
            "cpg_body_phase_shift": (cpg_body_phase_shift, 0.20, 0.90),
            "cpg_alpha": (cpg_alpha, 5.0, 15.0),
            "cpg_coupling": (cpg_coupling, 0.5, 4.0),
        }
    for parameter_name, (parameter_value, lower, upper) in cpg_parameter_bounds.items():
        if not math.isfinite(parameter_value) or not lower <= parameter_value <= upper:
            raise ValueError(
                f"{parameter_name} fuori intervallo: atteso [{lower}, {upper}], "
                f"ricevuto {parameter_value}."
            )

    # Applica i parametri prima di reinizializzare gli oscillatori.
    active_frequency = cpg_frequency
    active_body_amplitude = cpg_body_amplitude
    LEG_AMPLITUDE = cpg_leg_amplitude
    BODY_PHASE_SHIFT = cpg_body_phase_shift
    alpha = cpg_alpha
    coupling = cpg_coupling

    v14_blend50.update(enabled=request.get("v14_blend50") is True,
                       blend=None, state=None, previous=None)
    if v14_blend50["enabled"] and not request.get("hybrid_mode"):
        raise ValueError("V14 richiede la modalita ibrida")
    perturb_force_n = float(request.get("perturb_force_n", 0.0))
    perturbation_at_s = float(
        request.get("perturb_at_s", DEFAULT_PERTURBATION_AT_S)
    )
    if (
        not math.isfinite(perturbation_at_s)
        or perturbation_at_s < 0.0
        or perturbation_at_s + PERTURBATION_DURATION_S >= MAX_EPISODE_SECONDS
    ):
        raise ValueError(
            "L'istante della perturbazione deve essere compreso tra 0 e "
            f"{MAX_EPISODE_SECONDS - PERTURBATION_DURATION_S:.2f} s."
        )
    if not math.isfinite(perturb_force_n) or abs(perturb_force_n) > MAX_PERTURBATION_FORCE_N + 1e-9:
        raise ValueError(
            f"Forza di perturbazione ammessa: da {-MAX_PERTURBATION_FORCE_N:.2f} "
            f"a +{MAX_PERTURBATION_FORCE_N:.2f} N."
        )
    record_episode_trajectory = bool(request.get("record_trajectory", False))
    record_contact_telemetry = bool(request.get("record_contact_telemetry", False))
    record_solid_contact_detail = bool(request.get("record_solid_contact_detail", False))
    if record_solid_contact_detail and not record_contact_telemetry:
        raise ValueError("record_solid_contact_detail richiede record_contact_telemetry=True.")
    requested_start_offset = float(request.get("start_offset_m", 0.0))
    if not math.isfinite(requested_start_offset):
        raise ValueError("Lo spostamento laterale iniziale deve essere finito.")
    if abs(requested_start_offset) > MAX_TEST_START_OFFSET_M + 1e-9:
        raise ValueError(
            f"Spostamento laterale massimo consentito: ±{MAX_TEST_START_OFFSET_M:.2f} m."
        )

    requested_yaw_correction_rad = float(request.get("start_yaw_correction_rad", 0.0))
    if not math.isfinite(requested_yaw_correction_rad) or abs(requested_yaw_correction_rad) > 0.20:
        raise ValueError("start_yaw_correction_rad deve essere finito e compreso tra -0.20 e +0.20 rad.")

    requested_slope = request.get("slope_deg")
    if requested_slope is None:
        selected_slope = choose_training_slope_deg()
        slope_source = "curriculum"
    else:
        selected_slope = float(requested_slope)
        slope_source = "valutazione"

    if not configure_ramp(selected_slope):
        return None

    # Ripristina la posa iniziale completa del robot dopo aver aggiornato la geometria.
    node.loadState(RESET_STATE_NAME)
    heading_before_correction_deg = get_robot_forward_heading_yaw_deg()
    if abs(requested_yaw_correction_rad) > 1e-12:
        corrected_rotation = compose_global_yaw_correction_sfr(
            rotation_field.getSFRotation(), requested_yaw_correction_rad
        )
        rotation_field.setSFRotation(corrected_rotation)
    heading_after_correction_deg = get_robot_forward_heading_yaw_deg()

    # Posizione iniziale: per il test di nuoto si può impostare un punto
    # assoluto nel volume Fluid, senza modificare terreno, rampa o geometria.
    start_override = request.get("start_position_override")
    current_start_position_override = None
    if start_override is not None:
        if not isinstance(start_override, (list, tuple)) or len(start_override) != 3:
            raise ValueError("start_position_override deve contenere [x, y, z].")
        start_override = [float(v) for v in start_override]
        if not all(math.isfinite(v) for v in start_override):
            raise ValueError("start_position_override contiene valori non finiti.")
        if WATER_VOLUME is None or not position_inside_water_volume(start_override):
            raise ValueError("La posizione iniziale richiesta non è interna al volume Fluid.")
        robot_translation = start_override[:]
        current_start_position_override = start_override[:]
    else:
        robot_translation = list(translation_field.getSFVec3f())
        robot_translation[0] += requested_start_offset
    translation_field.setSFVec3f(robot_translation)
    node.resetPhysics()

    current_start_lateral_offset_m = requested_start_offset
    print("POSIZIONE DOPO RESET:", node.getPosition())
    if current_start_position_override is not None:
        print("POSIZIONE ACQUATICA ASSOLUTA:", [round(v, 4) for v in current_start_position_override])
    else:
        print("SPOSTAMENTO LATERALE RICHIESTO:", f"{requested_start_offset:+.3f} m")
    print("PENDENZA SELEZIONATA:", f"{-selected_slope:.2f}° ({slope_source})")

    # I valori attivi sono già stati impostati dai parametri del reset.
    reset_cpg(cpg_initial_phase_offset_rad)

    for motor in body_motors:
        motor.setPosition(0.0)
    for i, motor in enumerate(leg_motors):
        target_angle = aquatic_fold_angles_rad[i] if aquatic_legs_locked else 0.0
        motor.setPosition(target_angle)
    for motor in fold_motors:
        if motor is not None:
            motor.setPosition(0.0)

    settling_steps = max(1, round(0.5 / dt))
    for _ in range(settling_steps):
        if robot.step(timestep) == -1:
            return None

    heading_after_correction_deg = get_robot_forward_heading_yaw_deg()
    print("HEADING ASSE LONGITUDINALE (locale +X):",
          f"{heading_before_correction_deg:.3f}° -> {heading_after_correction_deg:.3f}°",
          f"(correzione {math.degrees(requested_yaw_correction_rad):+.3f}°; obiettivo 90°)")

    # Aggiorna il conteggio iniziale dopo il ripristino dello stato e
    # l'assestamento: evita di riportare dati di immersione del reset precedente.
    if hybrid_mode:
        hybrid_immersion_count = len(get_solid_centers_inside_water())
        hybrid_immersion_fraction = hybrid_immersion_count / float(max(1, len(SOLID_DEFINITIONS)))
        hybrid_blend = 0.0
        hybrid_target_blend = 0.0
        hybrid_water_latched = False
        hybrid_exit_no_immersion_s = 0.0
        hybrid_mode_label = "LAND"

    position = list(node.getPosition())
    episode_initial_position = position.copy()
    episode_initial_com_position = get_center_of_mass_position()
    episode_current_com_position = episode_initial_com_position[:]
    episode_com_lateral_velocity_m_s = 0.0
    episode_actions = 0
    episode_max_lateral = 0.0
    episode_elapsed_s = 0.0
    perturbation_started = False
    perturbation_force_steps = 0
    perturbation_start_lateral_offset_m = None
    perturbation_started_at_s = None
    perturbation_phase_rad = None
    tilt = get_tilt_angle()
    episode_max_tilt = tilt

    observation = build_observation(
        position, 0.0, 0.0, tilt,
        active_frequency, active_body_amplitude
    )
    info = build_info(
        position, 0.0, 0.0, tilt,
        active_frequency, active_body_amplitude
    )
    info["initial_forward_heading_yaw_deg"] = float(get_robot_forward_heading_yaw_deg())
    info["initial_yaw_correction_rad"] = float(requested_yaw_correction_rad)
    info["initial_heading_before_correction_deg"] = float(heading_before_correction_deg)
    info["initial_heading_after_correction_deg"] = float(heading_after_correction_deg)
    info["scenario_esperimenti"] = True
    info["episode_ramp_setting_deg"] = -selected_slope
    info["requested_start_offset_m"] = current_start_lateral_offset_m
    info["start_position_override"] = current_start_position_override
    info["aquatic_parameter_mode"] = bool(aquatic_parameter_mode)
    info["base_robot_position"] = BASE_ROBOT_POSITION
    if record_contact_telemetry:
        try:
            initial_root_contacts, initial_all_contacts = get_contact_snapshot()
            info["initial_root_contact_count"] = len(initial_root_contacts)
            info["initial_all_contact_count"] = len(initial_all_contacts)
            info["initial_root_contact_points"] = initial_root_contacts
            info["initial_all_contact_points"] = initial_all_contacts
            initial_solid_counts, initial_solid_points, initial_solid_errors = get_solid_contact_snapshot()
            info["initial_solid_contact_counts"] = initial_solid_counts
            info["initial_solid_contact_points"] = initial_solid_points
            info["initial_solid_contact_api_errors"] = initial_solid_errors
            info["contact_tracking_enabled"] = bool(CONTACT_TRACKING_ENABLED)
        except Exception as error:
            info["contact_api_error"] = str(error)
            info["contact_tracking_enabled"] = bool(CONTACT_TRACKING_ENABLED)

    return {"observation": observation, "info": info}


# =========================================================
# 9. ESECUZIONE DI UN'AZIONE PPO
# =========================================================

def execute_action(action):
    global v9_last, v9_bias, v9_heading, v9_vx
    if not v9_enabled or not hybrid_mode:
        raise ValueError("Reset V9 richiesto")
    if len(action) != 4 or not math.isfinite(float(action[3])) or abs(float(action[3])) > 1: raise ValueError("Azione V17 non valida")
    leg_delta_v17 = float(action[3])
    action = action[:3]
    v9_cmd = v9_limits(action)
    global episode_actions
    global active_frequency, active_body_amplitude, LEG_AMPLITUDE
    global fixed_cpg_mode, cpg_initial_phase_offset_rad
    global episode_max_lateral, episode_max_tilt, episode_elapsed_s
    global episode_current_com_position, episode_com_lateral_velocity_m_s
    global perturbation_started, perturbation_force_steps
    global perturbation_start_lateral_offset_m, perturbation_started_at_s
    global perturbation_phase_rad

    if fixed_cpg_mode:
        # Il baseline CPG usa esattamente [1.30 Hz, 0.28, 0.45].
        target_frequency = active_frequency
        target_body_amplitude = active_body_amplitude
        target_leg_amplitude = clamp(0.45 + 0.05 * leg_delta_v17, 0.40, 0.50)
        action_values = [0.0, 0.0, 0.0]
    else:
        target_frequency, target_body_amplitude, target_leg_amplitude = decode_action(action)
        action_values = [float(v) for v in action]

    start_frequency = active_frequency
    start_body_amplitude = active_body_amplitude
    start_leg_amplitude = LEG_AMPLITUDE
    start_position = list(node.getPosition())
    previous_position = start_position[:]
    previous_com_position = get_center_of_mass_position()

    total_reward = 0.0
    total_forward = 0.0
    total_body_lateral_penalty = 0.0
    total_com_lateral_penalty = 0.0
    total_com_velocity_penalty = 0.0
    total_stability_penalty = 0.0

    # Penalità piccola e limitata per evitare cambi troppo bruschi tra azioni.
    normalized_action_delta = [
        (target_frequency - start_frequency) / (ACTION_BOUNDS[0][1] - ACTION_BOUNDS[0][0]),
        (target_body_amplitude - start_body_amplitude) / (ACTION_BOUNDS[1][1] - ACTION_BOUNDS[1][0]),
        (target_leg_amplitude - start_leg_amplitude) / (ACTION_BOUNDS[2][1] - ACTION_BOUNDS[2][0]),
    ]
    smoothness_penalty = SMOOTHNESS_REWARD_WEIGHT * sum(v * v for v in normalized_action_delta)

    position = start_position[:]
    tilt = get_tilt_angle()
    terminated = False
    reason = None
    actual_steps = 0
    trajectory_samples = []
    previous_sample_position = start_position[:]
    previous_sample_time = episode_elapsed_s
    next_internal_status_s = (math.floor(episode_elapsed_s / 5.0) + 1) * 5.0

    for step_index in range(STEPS_PER_ACTION):
        action_blend = (step_index + 1) / STEPS_PER_ACTION
        if hybrid_mode:
            # Le uscite sono aggiornate ogni timestep fisico e non ad ogni
            # azione TCP: il blending resta continuo anche tra blocchi da 0.5 s.
            if v14_blend50["enabled"] and not perturbation_started:
                v14_blend50["previous"] = float(hybrid_blend)
            update_hybrid_transition()
            LEG_AMPLITUDE = start_leg_amplitude + (target_leg_amplitude - start_leg_amplitude) * action_blend
        else:
            active_frequency = start_frequency + (target_frequency - start_frequency) * action_blend
            active_body_amplitude = start_body_amplitude + (target_body_amplitude - start_body_amplitude) * action_blend
            LEG_AMPLITUDE = start_leg_amplitude + (target_leg_amplitude - start_leg_amplitude) * action_blend

        pd = aquatic_steering_bias_rad if aquatic_steering_active else 0.0
        vf, va, v9_bias = v9_output(active_frequency, active_body_amplitude,
                                     v9_last, v9_cmd, action_blend, pd)
        update_cpg(vf, va)

        if (
            perturb_force_n != 0.0
            and not perturbation_started
            and (
                (hybrid_mode and hybrid_mode_label == "TRANSITION"
                 and v14_blend50["previous"] < 0.50 <= hybrid_blend)
                if v14_blend50["enabled"]
                else episode_elapsed_s >= perturbation_at_s - 1e-9
            )
        ):
            perturbation_started = True
            perturbation_started_at_s = float(episode_elapsed_s)
            if v14_blend50["enabled"]:
                v14_blend50.update(blend=float(hybrid_blend), state=hybrid_mode_label)
            perturbation_phase_rad = math.atan2(body_y[0], body_x[0]) % (2.0 * math.pi)
            perturbation_start_lateral_offset_m = float(node.getPosition()[0]) - episode_initial_position[0]
            print(
                "PERTURBAZIONE LATERALE AVVIATA:",
                f"forza X={perturb_force_n:+.3f} N",
                f"durata={PERTURBATION_DURATION_S:.2f} s",
                f"tempo={episode_elapsed_s:.3f} s",
                f"fase tronco={math.degrees(perturbation_phase_rad):.1f}°",
            )

        force_active = (
            perturbation_started
            and perturbation_started_at_s is not None
            and episode_elapsed_s < perturbation_started_at_s + PERTURBATION_DURATION_S - 1e-9
        )
        if force_active:
            node.addForce([perturb_force_n, 0.0, 0.0], False)
            perturbation_force_steps += 1

        if robot.step(timestep) == -1:
            return None

        episode_elapsed_s += dt
        position = list(node.getPosition())
        com_position = get_center_of_mass_position()
        raw_com_lateral_velocity = (
            com_position[0] - previous_com_position[0]
        ) / dt if dt > 0 else 0.0
        # Filtro EMA della velocità laterale del COM.
        episode_com_lateral_velocity_m_s = (
            0.25 * raw_com_lateral_velocity
            + 0.75 * episode_com_lateral_velocity_m_s
        )

        # V10: aggiornamento controllo direzionale acquatico.
        update_aquatic_steering(
            com_position,
            raw_com_lateral_velocity
        )

        k9 = 1.0 - math.exp(-dt / 0.40)
        v9_vx += k9 * (raw_com_lateral_velocity - v9_vx)
        yaw9 = (get_robot_forward_heading_yaw_deg() - 90.0 + 180.0) % 360.0 - 180.0
        v9_heading += k9 * (((yaw9 - v9_heading + 180.0) % 360.0) - 180.0)
        episode_current_com_position = com_position[:]

        tilt = get_tilt_angle()
        episode_max_tilt = max(episode_max_tilt, tilt)
        delta_y = position[1] - previous_position[1]
        progress_reward = delta_y

        lateral_delta_x = position[0] - previous_position[0]
        lateral_velocity = lateral_delta_x / dt if dt > 0 else 0.0
        lateral_offset = abs(position[0] - episode_initial_position[0])
        com_lateral_offset = abs(com_position[0] - episode_initial_com_position[0])
        com_lateral_velocity_abs = abs(episode_com_lateral_velocity_m_s)
        episode_max_lateral = max(episode_max_lateral, lateral_offset)

        body_lateral_penalty = BODY_LATERAL_REWARD_WEIGHT * lateral_offset * dt
        com_lateral_penalty = COM_LATERAL_REWARD_WEIGHT * com_lateral_offset * dt
        com_velocity_penalty = COM_VELOCITY_REWARD_WEIGHT * min(com_lateral_velocity_abs, 1.0) * dt
        stability_penalty = 0.002 * max(0.0, tilt - 10.0) * dt

        step_reward = (
            progress_reward - body_lateral_penalty - com_lateral_penalty
            - com_velocity_penalty - stability_penalty
        )
        total_reward += step_reward
        total_forward += progress_reward
        total_body_lateral_penalty += body_lateral_penalty
        total_com_lateral_penalty += com_lateral_penalty
        total_com_velocity_penalty += com_velocity_penalty
        total_stability_penalty += stability_penalty

        actual_steps += 1

        sample_this_step = (step_index % WATER_SAMPLE_EVERY_STEPS == 0)
        root_contact_count = None
        all_contact_count = None
        solid_contact_counts = {}
        solid_contact_points = []
        solid_contact_api_errors = {}
        contact_api_error = ""

        if record_episode_trajectory and sample_this_step:
            surface_slope_rad, on_ramp_sample = get_surface_info(position)
            trunk_phase = math.atan2(body_y[0], body_x[0]) % (2.0 * math.pi)
            immersed_solid_centers = get_solid_centers_inside_water()

            # I contatti vengono interrogati solo alla frequenza di campionamento
            # (20 ms), non a ogni timestep fisico (4 ms). Per questa prova basta
            # il conteggio aggregato del robot; i dettagli per Solid sono opzionali.
            if record_contact_telemetry:
                try:
                    root_contact_count = len(node.getContactPoints(False) or [])
                    all_contact_count = len(node.getContactPoints(True) or [])
                    if record_solid_contact_detail:
                        solid_contact_counts, solid_contact_points, solid_contact_api_errors = get_solid_contact_snapshot()
                except Exception as error:
                    root_contact_count = -1
                    all_contact_count = -1
                    contact_api_error = str(error)
                    solid_contact_api_errors = {"GENERAL": str(error)}

            vertical_velocity = (position[2] - previous_sample_position[2]) / max(
                episode_elapsed_s - previous_sample_time, dt
            )
            trajectory_samples.append({
                "time_s": float(episode_elapsed_s),
                "x_m": float(position[0]), "y_m": float(position[1]), "z_m": float(position[2]),
                "robot_forward_heading_yaw_deg": float(get_robot_forward_heading_yaw_deg()),
                "heading_error_from_global_plus_y_deg": float(wrap_degrees(get_robot_forward_heading_yaw_deg() - 90.0)),
                "com_x_m": float(com_position[0]), "com_y_m": float(com_position[1]), "com_z_m": float(com_position[2]),
                "vertical_velocity_m_s": float(vertical_velocity),
                "water_surface_z_m": float(WATER_VOLUME["z_surface_m"]),
                "water_bottom_z_m": float(WATER_VOLUME["z_min_m"]),
                "root_center_inside_water_box": bool(position_inside_water_volume(position)),
                "com_center_inside_water_box": bool(position_inside_water_volume(com_position)),
                "solid_centers_inside_water_count": int(len(immersed_solid_centers)),
                "solid_centers_inside_water": ";".join(immersed_solid_centers),
                "com_lateral_offset_m": float(com_position[0] - episode_initial_com_position[0]),
                "com_lateral_velocity_m_s": float(episode_com_lateral_velocity_m_s),
                "aquatic_steering_enabled": bool(aquatic_steering_enabled),
                "aquatic_steering_active": bool(aquatic_steering_active),
                "aquatic_steering_target_x_m": (
                    None if aquatic_steering_target_x_m is None
                    else float(aquatic_steering_target_x_m)
                ),
                "aquatic_steering_error_m": float(aquatic_steering_error_m),
                "aquatic_steering_filtered_vx_m_s": float(
                    aquatic_steering_filtered_vx_m_s
                ),
                "aquatic_steering_bias_rad": float(aquatic_steering_bias_rad),
                "lateral_offset_m": float(position[0] - episode_initial_position[0]),
                "forward_progress_m": float(position[1] - episode_initial_position[1]),
                "lateral_velocity_m_s": float(lateral_velocity),
                "tilt_deg": float(tilt),
                "surface_slope_deg": float(math.degrees(surface_slope_rad)),
                "on_ramp": bool(on_ramp_sample),
                "frequency_hz": float(active_frequency),
                "body_amplitude": float(active_body_amplitude),
                "leg_amplitude": float(LEG_AMPLITUDE),
                "aquatic_legs_locked": bool(aquatic_legs_locked),
                "hybrid_mode": bool(hybrid_mode),
                "hybrid_state": str(hybrid_mode_label),
                "hybrid_blend": float(hybrid_blend),
                "hybrid_target_blend": float(hybrid_target_blend),
                "hybrid_immersion_centers": int(hybrid_immersion_count),
                "hybrid_immersion_fraction_proxy": float(hybrid_immersion_fraction),
                "hybrid_front_contact_points": int(hybrid_front_contact_points),
                "hybrid_rear_contact_points": int(hybrid_rear_contact_points),
                "hybrid_front_no_contact_s": float(hybrid_front_no_contact_s),
                "hybrid_rear_no_contact_s": float(hybrid_rear_no_contact_s),
                "hybrid_forward_progress_window_m": float(hybrid_forward_progress_window_m),
                "hybrid_forward_window_duration_s": float(hybrid_forward_window_duration_s),
                "hybrid_rear_stall_fold_triggered": bool(hybrid_rear_stall_fold_triggered),
                "hybrid_rear_fold_reason": str(hybrid_rear_fold_reason),
                "hybrid_front_fold_blend": float(max(hybrid_leg_fold_blend[0:2])),
                "hybrid_rear_fold_blend": float(max(hybrid_leg_fold_blend[2:4])),

                "hybrid_front_leg_1_fold_blend": float(hybrid_leg_fold_blend[0]),
                "hybrid_front_leg_2_fold_blend": float(hybrid_leg_fold_blend[1]),
                "hybrid_rear_leg_1_fold_blend": float(hybrid_leg_fold_blend[2]),
                "hybrid_rear_leg_2_fold_blend": float(hybrid_leg_fold_blend[3]),
                "hybrid_leg_contact_counts": dict(hybrid_contact_counts),
                "hybrid_contact_tracking_valid": bool(hybrid_contact_tracking_valid),
                "hybrid_root_contact_points": int(hybrid_root_contact_points),
                "hybrid_unmapped_contact_points": int(hybrid_unmapped_contact_points),
                "hybrid_front_contact_seen": bool(hybrid_front_contact_seen),
                "hybrid_rear_contact_seen": bool(hybrid_rear_contact_seen),
                "hybrid_on_ramp": bool(hybrid_on_ramp),
                "hybrid_ramp_clearance_m": float(hybrid_ramp_clearance_m),
                "hybrid_transition_ready": bool(hybrid_transition_ready),
                "aquatic_leg_hold_angles_rad": [float(v) for v in aquatic_leg_hold_angles_rad],
                "aquatic_fold_angles_rad": [float(v) for v in aquatic_fold_angles_rad],
        "aquatic_fold_axis": "motor_leg axis1 (local -Y); motor_fold axis2 held at 0 if available",
                "cpg_wave_number": (None if cpg_wave_number is None else float(cpg_wave_number)),
                "cpg_phase_profile": str(cpg_phase_profile),
                "body_phase_offsets_rad": [float(v) for v in BODY_PHASE_OFFSETS_RAD],
                "action_frequency_norm": float(v9_cmd[0]),
                "action_amplitude_norm": float(v9_cmd[1]),
                "action_steering_norm": float(v9_cmd[2]),
                "target_frequency_hz": float(vf),
                "target_body_amplitude": float(va),
                "target_leg_amplitude": float(target_leg_amplitude),
        "hybrid_mode": bool(hybrid_mode),
        "hybrid_state": str(hybrid_mode_label),
        "hybrid_blend": float(hybrid_blend),
        "hybrid_target_blend": float(hybrid_target_blend),
        "hybrid_immersion_centers": int(hybrid_immersion_count),
        "hybrid_immersion_fraction_proxy": float(hybrid_immersion_fraction),
                "trunk_phase_rad": float(trunk_phase),
                "trunk_phase_deg": float(math.degrees(trunk_phase)),
                "perturbation_force_active": bool(force_active),
                "perturbation_force_n": float(perturb_force_n if force_active else 0.0),
                "root_contact_count": (None if root_contact_count is None else int(root_contact_count)),
                "all_contact_count": (None if all_contact_count is None else int(all_contact_count)),
                "solid_contact_counts": solid_contact_counts,
                "solid_contact_points": solid_contact_points,
                "solid_contact_api_errors": solid_contact_api_errors,
                "contact_api_error": contact_api_error,
            })
            previous_sample_position = position[:]
            previous_sample_time = episode_elapsed_s

        previous_position = position[:]
        previous_com_position = com_position[:]

        # Aggiornamenti diagnostici solo in console: non richiedono scambi TCP
        # e quindi non interrompono la simulazione ogni 5 secondi.
        if episode_elapsed_s + 1e-9 >= next_internal_status_s:
            if hybrid_mode:
                print(
                    f"HYBRID t={episode_elapsed_s:5.1f}s | Y={position[1]:+.3f} m "
                    f"| immersed={hybrid_immersion_count}/16 | blend={hybrid_blend:.2f} "
                    f"| state={hybrid_mode_label} | contacts ant/post="
                    f"{hybrid_front_contact_points}/{hybrid_rear_contact_points} "
                    f"| no-contact ant/post={hybrid_front_no_contact_fraction:.2f}/"
                    f"{hybrid_rear_no_contact_fraction:.2f} "
                    f"| fold ant/post={max(hybrid_leg_fold_blend[0:2]):.2f}/"
                    f"{max(hybrid_leg_fold_blend[2:4]):.2f} "
                    f"| rootCP={hybrid_root_contact_points} unmapped={hybrid_unmapped_contact_points} "
                    f"| dYwin={hybrid_forward_progress_window_m:+.3f}m "
                    f"| rear_stall_fold={hybrid_rear_stall_fold_triggered} "
                    f"| sensor={hybrid_contact_tracking_valid} | tilt={tilt:.1f} deg"
                )
            next_internal_status_s += 5.0

        if tilt > 45.0:
            terminated = True
            reason = "Inclinazione eccessiva"
            break
        # Limiti di sicurezza verificati internamente a ogni timestep fisico:
        # il client non può intervenire durante il singolo blocco TCP da 100 s.
        if lateral_offset > 0.50:
            terminated = True
            reason = "Deviazione laterale eccessiva"
            break
        if hybrid_mode and position[1] >= HYBRID_STOP_BEFORE_WALL_Y_M:
            terminated = True
            reason = f"Arresto preventivo prima della parete (Y={position[1]:.3f} m)"
            break
        if hybrid_mode and abs(position[0]) >= HYBRID_STOP_BEFORE_SIDE_WALL_X_ABS_M:
            terminated = True
            reason = f"Arresto preventivo prima della parete laterale (X={position[0]:.3f} m)"
            break

    # Il costo di fluidità è conteggiato una sola volta per azione.
    smoothness_penalty = SMOOTHNESS_REWARD_WEIGHT * sum((x-y)**2 for x,y in zip(v9_cmd,v9_last))
    v9_last = v9_cmd
    total_reward -= smoothness_penalty
    elapsed = actual_steps * dt
    if elapsed > 0.0:
        vx = (position[0] - start_position[0]) / elapsed
        vy = (position[1] - start_position[1]) / elapsed
    else:
        vx = 0.0
        vy = 0.0

    success9 = terminated and str(reason).startswith("Arresto preventivo prima della parete (Y=")
    termination_penalty = 1.0 if terminated and not success9 else 0.0
    total_reward -= termination_penalty

    episode_actions += 1
    truncated = episode_actions >= MAX_EPISODE_ACTIONS and not terminated

    observation = build_observation(position, vx, vy, tilt, vf, va)
    info = build_info(position, vx, vy, tilt, active_frequency, active_body_amplitude)
    info.update({
        "forward_reward": total_forward,
        "body_lateral_penalty": total_body_lateral_penalty,
        "com_lateral_penalty": total_com_lateral_penalty,
        "com_velocity_penalty": total_com_velocity_penalty,
        "lateral_penalty": total_body_lateral_penalty + total_com_lateral_penalty + total_com_velocity_penalty,
        "stability_penalty": total_stability_penalty,
        "smoothness_penalty": smoothness_penalty,
        "termination_penalty": termination_penalty,
        "action_duration_s": elapsed,
        "episode_actions": episode_actions,
        "termination_reason": reason,
        "action_normalized": list(v9_cmd) + [leg_delta_v17],
        "is_success": success9,
        "v9_residual_before_startup_rad": v9_bias,
        "v9_bias_before_startup_rad": pd + v9_bias,
        "action_target_frequency_hz": float(vf),
        "action_target_body_amplitude": float(va),
        "action_target_leg_amplitude": float(target_leg_amplitude),
        "trajectory_samples": trajectory_samples if record_episode_trajectory else [],
    })
    return {
        "observation": observation,
        "reward": total_reward,
        "terminated": terminated,
        "truncated": truncated,
        "info": info,
    }


# =========================================================
# 10. SERVER TCP
# =========================================================

HOST = "127.0.0.1"
PORT = 5009

server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind((HOST, PORT))
server.listen(1)
server.settimeout(0.1)

print("\n===================================")
print("PPO4 | TCP 5009 | 24 osservazioni | 4 azioni | 0.20 s", flush=True)
print("===================================\n")

connection = None
pending_data = bytearray()


def send_message(data):
    message = json.dumps(data) + "\n"
    connection.sendall(message.encode("utf-8"))


def receive_request():
    """Riceve una richiesta TCP senza far avanzare la simulazione durante l'attesa.

    In modalità sincrona Webots resta fermo finché il controller non richiama
    robot.step(). In questo modo non vengono introdotti passi fisici non
    controllati e non registrati mentre il client PPO prepara l'azione successiva.
    """
    global pending_data

    while b"\n" not in pending_data:
        try:
            chunk = connection.recv(4096)
        except socket.timeout:
            # Non chiamare robot.step() qui: l'attesa TCP deve lasciare
            # invariato il tempo simulato. Il prossimo step avverrà in
            # execute_action() quando arriva una nuova azione.
            continue

        if not chunk:
            return None

        pending_data.extend(chunk)

    line, _, remainder = pending_data.partition(b"\n")
    pending_data = bytearray(remainder)
    return json.loads(line.decode("utf-8"))


# =========================================================
# 11. CICLO DI COMUNICAZIONE
# =========================================================

try:
    # Un primo step rende disponibili gli ID pubblici dei nodi dopo la
    # conversione del PROTO in Base Nodes. Lo stato iniziale del robot è già
    # stato salvato prima di questo step, quindi i reset sperimentali restano
    # ancorati alla posa originale del mondo.
    if robot.step(timestep) == -1:
        raise RuntimeError("Simulazione terminata prima della mappatura dei Solid.")
    try:
        # Il Robot root viene letto a ogni timestep per posizione e orientamento:
        # lo streaming evita richieste Supervisor request-response ripetute.
        node.enablePoseTracking(0)
        print("Pose tracking Robot root attivo a ogni timestep.")
    except Exception as exc:
        print("ATTENZIONE: pose tracking Robot root non attivo:", exc)
    SOLID_NODES = build_solid_node_map()
    enable_limb_contact_tracking()
    WATER_VOLUME = read_water_volume_bounds()
    print("\nVOLUME FLUIDO WEBOTS (DEF WATER)")
    print("  Nome:", WATER_VOLUME["name"])
    print("  Densita':", round(WATER_VOLUME["density_kg_m3"], 3), "kg/m^3")
    print("  Viscosita':", WATER_VOLUME["viscosity_pa_s"], "Pa s")
    print("  Superficie acqua Z:", round(WATER_VOLUME["z_surface_m"], 4), "m")
    print("  Fondo volume Z:", round(WATER_VOLUME["z_min_m"], 4), "m")
    print("  Solid robot con centro nel volume:", len(get_solid_centers_inside_water()))

    while robot.step(timestep) != -1:
        try:
            connection, address = server.accept()
            print("Connessione ricevuta da:", address)
            break
        except socket.timeout:
            continue

    if connection is not None:
        connection.settimeout(0.1)
        while True:
            try:
                request = receive_request()
                if request is None:
                    print("Connessione TCP chiusa.")
                    break

                command = request.get("type")
                if command == "reset":
                    result = reset_episode(request)
                    if result is None:
                        break
                    send_message({"ok": True, **result})

                elif command == "step":
                    result = execute_action(request.get("action", []))
                    if result is None:
                        break
                    send_message({"ok": True, **result})
                    print(
                        "Azione:",
                        [round(float(v), 3) for v in request.get("action", [])],
                        "| Reward:", round(result["reward"], 4),
                        "| Avanzamento:", round(
                            result["info"]["forward_progress_m"], 3
                        ),
                        "| Pendenza:", round(
                            result["info"]["surface_slope_deg"], 2
                        ),
                        "| Frequenza:", round(
                            result["info"]["frequency"], 3
                        ),
                        "| Ampiezza:", round(
                            result["info"]["body_amplitude"], 3
                        ),
                    )
                else:
                    send_message({"ok": False, "error": "Comando non riconosciuto."})

            except json.JSONDecodeError as error:
                send_message({"ok": False, "error": str(error)})
            except (OSError, ConnectionError) as error:
                print("Errore di comunicazione:", error)
                break
            except (ValueError, TypeError) as error:
                send_message({"ok": False, "error": str(error)})

finally:
    if connection is not None:
        connection.close()
    server.close()
    print("Server TCP terminato.")
