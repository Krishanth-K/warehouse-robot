"""Read-only views of the EWHR ontology used by the nodes.

The ontology says *what* exists and how it is related: situations, norms and
their deontic types, plans, actions, facts, derogations, dilemmas, roles and
places. Only terms of the original TBox are used. Everything the TBox has no
term for (coordinates, speeds, durations, which places a task visits) is read
from `config/world_model.yaml`, keyed by ontology individual names.

Derived relations (no extra ontology terms):

- fulfilment facts of a norm N: the Facts `ewhr:establishes`-ed by the
  AgentActions of every plan that `nep:satisfies` N, restricted to actions whose
  `ewhr:has_precondition` is a situation N `nep:is_involved_in`.
- restricted areas of a Prohibition: every WarehouseArea with
  `ewhr:area_type ewhr:restricted_area`.
- who may authorise a Derogation D: agents `nep:assigned_to` a role that
  `nep:stipulates` a norm D `nep:temporarily_suspends`.
- the mitigation principle of a dilemma: a principle whose
  `nep:ranks_preferred_norm` is one of the norms the dilemma is `nep:caused_by`.
- the derogations that resolve a dilemma: those `nep:activates`-d by an action of
  a plan that `nep:satisfies` one of the dilemma's causing norms.

Site calibration for the real robot: `config/site_overrides.yaml` may override
the coordinates of named individuals.
"""

import os
from typing import Dict, List, Optional, Tuple

EWHR = "file://ewhr#"
NEP = "file://nep#"
DEONTIC_TYPES = ("Obligation", "Prohibition", "Permission")

_PREFIXES = f"PREFIX ewhr: <{EWHR}>\nPREFIX nep: <{NEP}>\n"


def _name(entity) -> Optional[str]:
    if entity is None:
        return None
    return getattr(entity, "name", str(entity))


def _rows(world, query: str) -> list:
    return list(world.sparql(_PREFIXES + query, error_on_undefined_entities=False))


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------

def parse_boundary(text: str) -> List[Tuple[float, float]]:
    """Parse "x1,y1 x2,y2 ..." into a list of (x, y) tuples."""
    pts = []
    for pair in (text or "").split():
        x, y = pair.split(",")
        pts.append((float(x), float(y)))
    return pts


def point_in_polygon(x: float, y: float, poly) -> bool:
    inside = False
    n = len(poly)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y):
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < x_cross:
                inside = not inside
        j = i
    return inside


def distance_to_polygon(x: float, y: float, poly) -> float:
    """Euclidean distance from a point to a polygon (0 inside)."""
    if point_in_polygon(x, y, poly):
        return 0.0
    best = float("inf")
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        seg = dx * dx + dy * dy
        t = 0.0 if seg == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / seg))
        px, py = x1 + t * dx, y1 + t * dy
        best = min(best, ((x - px) ** 2 + (y - py) ** 2) ** 0.5)
    return best


def _config_candidates(filename: str) -> List[str]:
    candidates = [os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", filename)]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory("startover"), "config", filename))
    except Exception:
        pass
    return candidates


def _load_yaml(filename: str) -> dict:
    try:
        import yaml
    except ImportError:
        return {}
    for path in _config_candidates(filename):
        if os.path.exists(path):
            with open(path) as f:
                return yaml.safe_load(f) or {}
    return {}


def load_parameters() -> dict:
    """`config/world_model.yaml`: values the TBox has no term for, keyed by individual name."""
    return _load_yaml("world_model.yaml")


def _load_overrides() -> dict:
    return _load_yaml("site_overrides.yaml").get("overrides", {}) or {}


def load_world_model(world, overrides: Optional[dict] = None, params: Optional[dict] = None) -> dict:
    """Return {'places': {name: {x, y, radius}}, 'areas': {name: {...}}, 'task': {...}}.

    The ontology lists the places (WarehouseArea and WarehouseObject individuals
    of `ewhr:The_Warehouse`) and each area's `ewhr:area_type`; coordinates come
    from `config/world_model.yaml`.
    """
    params = load_parameters() if params is None else params
    cfg_places = params.get("places", {}) or {}

    known = {_name(i) for (i,) in _rows(world, """
        SELECT ?i WHERE {
            { ?w ewhr:has_floor_plan_with ?i . } UNION { ?w ewhr:configured_with ?i . }
        }""")}
    area_types = {_name(a): _name(t) for a, t in _rows(world, "SELECT ?a ?t WHERE { ?a ewhr:area_type ?t . }")}

    places: Dict[str, dict] = {}
    areas: Dict[str, dict] = {}
    for name, cfg in cfg_places.items():
        if name not in known and name not in area_types:
            continue  # only individuals the ontology knows about
        radius = float(cfg.get("radius", 0.8 if "boundary" not in cfg else 0.0))
        if "x" in cfg and "y" in cfg:
            places[name] = {"x": float(cfg["x"]), "y": float(cfg["y"]), "radius": radius}
        if "boundary" in cfg:
            areas[name] = {
                "boundary": parse_boundary(cfg["boundary"]),
                "radius": radius,
                "area_type": area_types.get(name),
            }

    task = {}
    rows = _rows(world, "SELECT ?t ?g WHERE { ?t a nep:TaskAssignment . OPTIONAL { ?t nep:has_as_goal ?g . } }")
    if rows:
        t, goal = rows[0]
        route = (params.get("tasks", {}) or {}).get(_name(t), {}) or {}
        task = {"name": _name(t), "goal": _name(goal),
                "start": route.get("start"), "pickup": route.get("pickup"), "deliver": route.get("deliver")}

    overrides = _load_overrides() if overrides is None else overrides
    for name, ov in (overrides or {}).items():
        if not isinstance(ov, dict):
            continue
        if "boundary" in ov:
            areas.setdefault(name, {"radius": 0.0, "area_type": area_types.get(name)})["boundary"] = parse_boundary(ov["boundary"])
        point = {k: float(ov[k]) for k in ("x", "y", "radius") if k in ov}
        if point:
            places.setdefault(name, {"x": 0.0, "y": 0.0, "radius": 0.8}).update(point)
            if name in areas and "radius" in point:
                areas[name]["radius"] = point["radius"]

    return {"places": places, "areas": areas, "task": task}


# ---------------------------------------------------------------------------
# Norms
# ---------------------------------------------------------------------------

def get_norm_specs(world, params: Optional[dict] = None) -> Dict[str, dict]:
    """Everything the lifecycle and enforcement need to know about each norm."""
    params = load_parameters() if params is None else params
    caps = (params.get("speed_caps_mps", {}) or {})
    specs: Dict[str, dict] = {}

    def spec(n):
        return specs.setdefault(_name(n), {
            "deontic": None, "involved": set(), "fulfilment_facts": set(),
            "speed_cap": None, "restricted_areas": [],
            "principles": [], "theories": [], "conflicts_with": set(),
        })

    for n, _ in _rows(world, "SELECT ?n ?s WHERE { ?n nep:state ?s . }"):
        spec(n)
    for n, s in _rows(world, "SELECT ?n ?s WHERE { ?n nep:is_involved_in ?s . }"):
        spec(n)["involved"].add(_name(s))
    # Fulfilment: the facts the norm's own plans establish in the norm's own situations.
    for n, f in _rows(world, """
            SELECT ?n ?f WHERE {
                ?plan nep:satisfies ?n .
                ?plan nep:contains ?pa .
                ?pa nep:is_implemented_by ?act .
                ?act ewhr:establishes ?f .
                ?act ewhr:has_precondition ?s .
                ?n nep:is_involved_in ?s .
            }"""):
        spec(n)["fulfilment_facts"].add(_name(f))
    for n, p in _rows(world, "SELECT ?n ?p WHERE { ?n nep:accommodates ?p . }"):
        spec(n)["principles"].append(_name(p))
    for n, t in _rows(world, "SELECT ?n ?t WHERE { ?n nep:is_prescribed_by ?t . }"):
        spec(n)["theories"].append(_name(t))
    for a, b in _rows(world, "SELECT ?a ?b WHERE { ?a nep:conflicts_with ?b . }"):
        spec(a)["conflicts_with"].add(_name(b))
        spec(b)["conflicts_with"].add(_name(a))
    restricted = sorted(_name(a) for (a,) in _rows(world, "SELECT ?a WHERE { ?a ewhr:area_type ewhr:restricted_area . }"))
    for name, s in specs.items():
        ind = world.search_one(iri=f"{EWHR}{name}")
        if ind is not None:
            types = {getattr(c, "name", "") for c in ind.is_a}
            s["deontic"] = next((t for t in DEONTIC_TYPES if t in types), None)
        if s["deontic"] == "Prohibition":
            s["restricted_areas"] = list(restricted)
        if name in caps:
            s["speed_cap"] = float(caps[name])
    return specs


def robot_plan_repertoire(world, robot_name: str = "PR2_001") -> set:
    """Plans the robot may use: `robot nep:selects_plans_from ?r . ?r nep:includes ?p` (NEP top-down route)."""
    rows = _rows(world, f"""
        SELECT ?p WHERE {{
            ewhr:{robot_name} nep:selects_plans_from ?r .
            ?r nep:includes ?p .
        }}""")
    return {_name(p) for (p,) in rows}


def nominal_speed(params: Optional[dict] = None, default: float = 0.22) -> float:
    """Cruise speed when no speed obligation is active (`nominal_speed_mps` in config)."""
    params = load_parameters() if params is None else params
    return float(params.get("nominal_speed_mps", default))


# ---------------------------------------------------------------------------
# Derogations and roles
# ---------------------------------------------------------------------------

def get_derogation_specs(world, params: Optional[dict] = None) -> Dict[str, dict]:
    """{derogation: {suspends: [norm], max_duration: float|None, authorized_agents: {agent: role}}}.

    An agent may authorise D when it is `nep:assigned_to` a role that
    `nep:stipulates` a norm D `nep:temporarily_suspends`.
    """
    params = load_parameters() if params is None else params
    durations = params.get("derogation_max_duration_sec", {}) or {}
    specs: Dict[str, dict] = {}
    for d, n in _rows(world, "SELECT ?d ?n WHERE { ?d a nep:Derogation . ?d nep:temporarily_suspends ?n . }"):
        specs.setdefault(_name(d), {"suspends": [], "max_duration": None, "authorized_agents": {}})["suspends"].append(_name(n))
    for name, s in specs.items():
        if name in durations:
            s["max_duration"] = float(durations[name])
    for role, d, agent in _rows(world, """
            SELECT ?r ?d ?a WHERE {
                ?d nep:temporarily_suspends ?n .
                ?r nep:stipulates ?n .
                ?r nep:assigned_to ?a .
            }"""):
        if _name(d) in specs:
            specs[_name(d)]["authorized_agents"][_name(agent)] = _name(role)
    return specs


def get_action_derogation_links(world, action_name: str) -> Tuple[List[str], List[str]]:
    """(derogations the action nep:activates, derogations it nep:deactivates)."""
    act = f"ewhr:{action_name}"
    try:
        activates = [_name(d) for (d,) in _rows(world, f"SELECT ?d WHERE {{ {act} nep:activates ?d . }}")]
        deactivates = [_name(d) for (d,) in _rows(world, f"SELECT ?d WHERE {{ {act} nep:deactivates ?d . }}")]
    except Exception:
        return [], []
    return activates, deactivates


# ---------------------------------------------------------------------------
# Ethical dilemmas
# ---------------------------------------------------------------------------

def get_dilemma_specs(world, params=None) -> Dict[str, dict]:
    """{dilemma: {caused_by, principle, preferred, resolved_by, successor, timeout_sec}}.

    A mitigation principle belongs to the dilemma it `nep:ranks_preferred_norm`
    (the original TBox range is EthicalDilemma). The TBox has no term for which
    causing norm wins, so that comes from config `dilemma_preferred_norm` and
    must be one of the dilemma's `nep:caused_by` norms. A
    derogation resolves the dilemma when an action of a plan that satisfies one
    of its causing norms `nep:activates` it.
    """
    params = load_parameters() if params is None else params
    specs: Dict[str, dict] = {}
    for d, n in _rows(world, "SELECT ?d ?n WHERE { ?d a nep:EthicalDilemma . ?d nep:caused_by ?n . }"):
        specs.setdefault(_name(d), {
            "caused_by": set(), "principle": None, "preferred": [],
            "resolved_by": set(), "successor": None, "timeout_sec": None,
        })["caused_by"].add(_name(n))
    prefs = (params.get("dilemma_preferred_norm", {}) or {})
    for p, d in _rows(world, """
            SELECT ?p ?d WHERE {
                ?p a nep:DilemmaMitigationPrinciple .
                ?p nep:ranks_preferred_norm ?d .
                ?d a nep:EthicalDilemma .
            }"""):
        if _name(d) in specs:
            specs[_name(d)]["principle"] = _name(p)
            pref = prefs.get(_name(d))
            if pref in specs[_name(d)]["caused_by"]:
                specs[_name(d)]["preferred"] = [pref]
    for d, g in _rows(world, """
            SELECT ?d ?g WHERE {
                ?d a nep:EthicalDilemma .
                ?d nep:caused_by ?n .
                ?plan nep:satisfies ?n .
                ?plan nep:contains ?pa .
                ?pa nep:is_implemented_by ?act .
                ?act nep:activates ?g .
            }"""):
        specs[_name(d)]["resolved_by"].add(_name(g))
    for d, s in _rows(world, "SELECT ?d ?s WHERE { ?d a nep:EthicalDilemma . ?d nep:succeeds ?s . }"):
        specs[_name(d)]["successor"] = _name(s)
    for d, t in _rows(world, "SELECT ?d ?t WHERE { ?d a nep:EthicalDilemma . ?d ewhr:timeout_sec ?t . }"):
        specs[_name(d)]["timeout_sec"] = float(t)
    return specs
