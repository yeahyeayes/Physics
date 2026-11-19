import json
import math
import sys
import os

pi = 3.14159265358979

def resource_path(relative_path):
    try:
        base_path = sys._MEIPASS
    except Exception:
        base_path = os.path.abspath(".")
    return os.path.join(base_path, relative_path)


class SpringJoint:
    def __init__(self, node_a_id: str, node_b_id: str, rest_length: float, stiffness: float = 100.0, damping: float = 2.0):
        self.node_a_id = node_a_id
        self.node_b_id = node_b_id
        self.rest_length = rest_length
        self.stiffness = stiffness
        self.damping = damping


class PointAttractor:
    def __init__(self, x: float, y: float, strength: float = 5000.0):
        self.x = x
        self.y = y
        self.strength = strength


class PhysicsNode:
    def __init__(self, data: dict):
        self.raw_data = data
        self.id = data.get("id", "node_default")
        self.name = data.get("name", "Unnamed Node")

        trans = data.get("trans", {})
        self.pos = trans.get("pos", {"x": 0.0, "y": 200.0})
        self.vel = trans.get("vel", {"x": 0.0, "y": 0.0})
        self.angvel = trans.get("angvel", 0.0)
        self.torque = 0.0
        self.is_anchored = trans.get("isanc", False)
        self.is_grabbed = False
        self.rotation = trans.get("rot", 0.0)
        self.base_scale = trans.get("sca", {"x": 1.0, "y": 1.0})
        self.radius = 10.0 * max(self.base_scale["x"], self.base_scale["y"])

        phys = data.get("phys", {})
        self.mass = max(0.00000001, phys.get("mass", 1.0))
        self.friction = phys.get("fric", 0.8)
        self.bounce = phys.get("boun", 0.7)
        self.air_res = phys.get("air_res", 0.1)

        
        self.inertia = 0.5 * self.mass * (self.radius ** 2)
        self.inv_inertia = 1.0 / self.inertia if self.inertia > 0 else 0.0

        grav_obj = phys.get("grav_ovri", {"x": 0.0, "y": -9.81})
        raw_grav = grav_obj.get("y", -9.81) if isinstance(grav_obj, dict) else float(grav_obj)
        self.gravity = -abs(raw_grav) if raw_grav != 0 else 0.0

        self.squish = phys.get("squish", 0.0)
        self.accel = {"x": 0.0, "y": 0.0}
        self.last_force = {"x": 0.0, "y": 0.0}

        opttime = data.get("opttime", {})
        lig = opttime.get("lig", {})
        self.light_enabled = lig.get("ena", False)
        self.light_color = lig.get("col", "#FFD700")

        self.trail_history = []
        self.max_trail_length = 30

    def integrate_physics(self, dt: float, floor_y: float, sandbox_module):
        if self.is_anchored or self.is_grabbed:
            self.trail_history.append((self.pos["x"], self.pos["y"]))
            if len(self.trail_history) > self.max_trail_length:
                self.trail_history.pop(0)
            return

        if hasattr(sandbox_module, "custom_node_update"):
            try:
                sandbox_module.custom_node_update(self, dt)
            except Exception:
                pass

        total_accel_x = self.accel["x"]
        total_accel_y = (self.gravity * 10.0) + self.accel["y"]

        self.last_force["x"] = total_accel_x * self.mass
        self.last_force["y"] = total_accel_y * self.mass

 
        self.vel["x"] += total_accel_x * dt
        self.vel["y"] += total_accel_y * dt
        
        angular_accel = self.torque * self.inv_inertia
        self.angvel += angular_accel * dt
        
        self.accel = {"x": 0.0, "y": 0.0}
        self.torque = 0.0

        
        damping = max(0.0, 1.0 - self.air_res * dt)
        self.vel["x"] *= damping
        self.vel["y"] *= damping
        self.angvel *= damping

     
        self.pos["x"] += self.vel["x"] * dt
        self.pos["y"] += self.vel["y"] * dt
        self.rotation += self.angvel * dt

        
        bottom_edge = self.pos["y"] - self.radius
        if bottom_edge <= floor_y:
            self.pos["y"] = floor_y + self.radius
            if self.vel["y"] < 0:
                self.vel["y"] = -self.vel["y"] * self.bounce
            self.vel["x"] *= max(0.0, 1.0 - self.friction * dt)
            self.angvel *= max(0.0, 1.0 - self.friction * dt)

        self.trail_history.append((self.pos["x"], self.pos["y"]))
        if len(self.trail_history) > self.max_trail_length:
            self.trail_history.pop(0)


class PhysicsEngine:
    def __init__(self, floor_y: float = 0.0, sub_steps: int = 10, collision_iterations: int = 6):
        self.floor_y = floor_y
        self.sub_steps = sub_steps
        self.collision_iterations = collision_iterations
        self.is_paused = False
        self.time_scale = 1.0
        self.nodes: dict[str, PhysicsNode] = {}
        self.springs: list[SpringJoint] = []
        self.attractors: list[PointAttractor] = []
        self.formulas = {}
        self.load_formulas()

    def load_formulas(self):
        try:
            json_path = resource_path("formulas.json")
            with open(json_path, "r") as f:
                self.formulas = json.load(f)
        except Exception as e:
            print(f"Could not load formulas.json: {e}")
            self.formulas = {}

    def generate_formula_header(self) -> str:
        header = "# verity 67 \n"
        header += "# skibidi\n"
        header += "# holy sigma\n"
        header += "import math\n\n"

        motion_curves = self.formulas.get("motionCurves", {})
        for category, entry in motion_curves.items():
            for key, expr in entry.items():
                if key == "behavior":
                    continue
                fn_name = f"eval_{category}_{key}"
                header += f"def {fn_name}(t):\n    return {expr}\n\n"

        header += "def EvaluateFormula(category, curve_type, t):\n"
        header += "    fn_name = f'eval_{category}_{curve_type}'\n"
        header += "    if fn_name in globals():\n"
        header += "        return globals()[fn_name](t)\n"
        header += "    return t\n\n"

        return header

    def add_node(self, node: PhysicsNode):
        self.nodes[node.id] = node

    def add_spring(self, node_a_id: str, node_b_id: str, rest_length: float, stiffness: float = 100.0, damping: float = 2.0):
        self.springs.append(SpringJoint(node_a_id, node_b_id, rest_length, stiffness, damping))

    def add_attractor(self, x: float, y: float, strength: float = 5000.0):
        self.attractors.append(PointAttractor(x, y, strength))

    def load_node_from_file(self, filepath: str = "data.json") -> PhysicsNode:
        with open(filepath, "r") as f:
            data = json.load(f)

        if isinstance(data, list):
            first_node = None
            for item in data:
                node = PhysicsNode(item)
                self.add_node(node)
                if not first_node:
                    first_node = node
            return first_node
        else:
            node = PhysicsNode(data)
            self.add_node(node)
            return node

    def resolve_node_collisions(self):
        node_list = list(self.nodes.values())
        num_nodes = len(node_list)

        for _ in range(self.collision_iterations):
            for i in range(num_nodes):
                for j in range(i + 1, num_nodes):
                    a = node_list[i]
                    b = node_list[j]

                    dx = b.pos["x"] - a.pos["x"]
                    dy = b.pos["y"] - a.pos["y"]
                    dist = math.hypot(dx, dy)
                    min_dist = a.radius + b.radius

                    if dist < min_dist and dist > 0.00000001:
                        nx = dx / dist
                        ny = dy / dist
                        overlap = min_dist - dist

                        # Positional correction layer to prevent sinking
                        total_mass = a.mass + b.mass
                        if not a.is_anchored and not b.is_anchored:
                            a.pos["x"] -= nx * overlap * (b.mass / total_mass)
                            a.pos["y"] -= ny * overlap * (b.mass / total_mass)
                            b.pos["x"] += nx * overlap * (a.mass / total_mass)
                            b.pos["y"] += ny * overlap * (a.mass / total_mass)
                        elif not a.is_anchored:
                            a.pos["x"] -= nx * overlap
                            a.pos["y"] -= ny * overlap
                        elif not b.is_anchored:
                            b.pos["x"] += nx * overlap
                            b.pos["y"] += ny * overlap
                        rvx = b.vel["x"] - a.vel["x"]
                        rvy = b.vel["y"] - a.vel["y"]
                        vel_along_normal = rvx * nx + rvy * ny

                        if vel_along_normal < 0:
                            restitution = min(a.bounce, b.bounce)
                            impulse_mag = -(1.0 + restitution) * vel_along_normal
                            impulse_mag /= ((1.0 / a.mass) + (1.0 / b.mass))

                            impulse_x = impulse_mag * nx
                            impulse_y = impulse_mag * ny

                            if not a.is_anchored:
                                a.vel["x"] -= impulse_x / a.mass
                                a.vel["y"] -= impulse_y / a.mass
                            if not b.is_anchored:
                                b.vel["x"] += impulse_x / b.mass
                                b.vel["y"] += impulse_y / b.mass

    def apply_spring_forces(self):
        for spring in self.springs:
            a = self.nodes.get(spring.node_a_id)
            b = self.nodes.get(spring.node_b_id)
            if not a or not b:
                continue

            dx = b.pos["x"] - a.pos["x"]
            dy = b.pos["y"] - a.pos["y"]
            dist = math.hypot(dx, dy)
            if dist < 0.00000001:
                continue

            delta = dist - spring.rest_length
            force_mag = spring.stiffness * delta

            nx = dx / dist
            ny = dy / dist

            rvx = b.vel["x"] - a.vel["x"]
            rvy = b.vel["y"] - a.vel["y"]
            damping_force = (rvx * nx + rvy * ny) * spring.damping

            total_force = force_mag + damping_force
            fx = nx * total_force
            fy = ny * total_force

            if not a.is_anchored:
                a.accel["x"] += fx / a.mass
                a.accel["y"] += fy / a.mass
            if not b.is_anchored:
                b.accel["x"] -= fx / b.mass
                b.accel["y"] -= fy / b.mass

    def apply_attractors(self):
        for att in self.attractors:
            for node in self.nodes.values():
                if node.is_anchored:
                    continue
                dx = att.x - node.pos["x"]
                dy = att.y - node.pos["y"]
                dist_sq = max(0.00000001, dx ** 2 + dy ** 2)
                dist = math.sqrt(dist_sq)

                force_mag = att.strength / dist_sq
                node.accel["x"] += (dx / dist) * force_mag
                node.accel["y"] += (dy / dist) * force_mag

    def update(self, dt: float, sandbox_module):
        if not self.is_paused:
            scaled_dt = (dt * self.time_scale) / self.sub_steps

            for _ in range(self.sub_steps):
                self.apply_spring_forces()
                self.apply_attractors()

                for node in list(self.nodes.values()):
                    node.integrate_physics(scaled_dt, self.floor_y, sandbox_module)

                self.resolve_node_collisions()