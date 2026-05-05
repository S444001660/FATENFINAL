import math
import json
import os
import heapq
import re
from typing import List, Dict, Any, Optional, Tuple

METERS_PER_UNIT = 1.2
WALK_SPEED_MPS = 1.2

class NavigationService:
    def __init__(self):
        self.nodes = {}  # nodeId -> { x, y, roomId?, type }
        self.adj = {}    # nodeId -> [{ to, weight, accessible }]
        self.map_data = []
        self.nav_graph = {"nodes": {}, "edges": []}
        self._built = False
        self._load_data()

    def _load_data(self):
        """
        Dynamically extract MAP_DATA and NAV_GRAPH from the frontend assets.
        This ensures the Python brain stays in sync with the map layout.
        """
        try:
            assets_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(__file__))), "assets")
            map_data_js = os.path.join(assets_dir, "map-data.js")
            
            if not os.path.exists(map_data_js):
                return

            with open(map_data_js, 'r', encoding='utf-8') as f:
                content = f.read()

            # Extract MAP_DATA
            md_match = re.search(r'window\.MAP_DATA\s*=\s*\[', content)
            if not md_match:
                return
            md_start = md_match.start() + content[md_match.start():].find('[')
            md_end = content.find('// =================================================================', md_start)
            md_str = content[md_start:md_end].strip().rstrip(';')
            
            # Extract NAV_GRAPH
            ng_match = re.search(r'window\.NAV_GRAPH\s*=\s*\{', content)
            if not ng_match:
                return
            ng_start = ng_match.start() + content[ng_match.start():].find('{')
            ng_str = content[ng_start:].strip().rstrip(';')
            
            # Use a more lenient parser or clean up JS-isms
            def clean_js_to_json(s):
                # Remove trailing commas before closing braces/brackets
                s = re.sub(r',\s*([\]}])', r'\1', s)
                # Ensure keys are quoted (if they aren't)
                # (Simple version: assumes keys are word characters)
                s = re.sub(r'(\s+)(\w+):', r'\1"\2":', s)
                return s

            self.map_data = json.loads(clean_js_to_json(md_str))
            self.nav_graph = json.loads(clean_js_to_json(ng_str))
            
        except Exception as e:
            print(f"Navigation Data Loading Error: {e}")
            # Fallback empty data
            self.map_data = []
            self.nav_graph = {"nodes": {}, "edges": []}

    def build_graph(self):
        if not self.map_data:
            return

        self.nodes = {}
        self.adj = {}

        # 1. Create door nodes from MAP_DATA
        for room in self.map_data:
            doors = room.get("doors", [])
            for door in doors:
                node_id = f"{room['id']}__{door['id']}"
                self.nodes[node_id] = {
                    "x": door["x"],
                    "y": door["y"],
                    "roomId": room["id"],
                    "type": "stairs" if room.get("type") == "stairs" else "door"
                }

        # 2. Merge manually-defined waypoint nodes
        for node_id, node_data in self.nav_graph.get("nodes", {}).items():
            self.nodes[node_id] = node_data.copy()

        # 3. Build adjacency list from edges
        for node_id in self.nodes:
            self.adj[node_id] = []

        for edge in self.nav_graph.get("edges", []):
            u = edge["from"]
            v = edge["to"]
            if u not in self.nodes or v not in self.nodes:
                continue

            node_a = self.nodes[u]
            node_b = self.nodes[v]

            weight = edge.get("weight")
            if weight is None:
                weight = math.hypot(node_a["x"] - node_b["x"], node_a["y"] - node_b["y"])

            accessible = edge.get("accessible", True)

            self.adj[u].append({"to": v, "weight": weight, "accessible": accessible})
            if not edge.get("oneWay", False):
                self.adj[v].append({"to": u, "weight": weight, "accessible": accessible})

        # 4. Auto-snap doors
        self._auto_snap_doors()
        self._built = True

    def _project_point_on_segment(self, px, py, ax, ay, bx, by):
        dx = bx - ax
        dy = by - ay
        len_sq = dx * dx + dy * dy
        if len_sq == 0:
            return {"x": ax, "y": ay, "dist": math.hypot(px - ax, py - ay), "t": 0}
        t = ((px - ax) * dx + (py - ay) * dy) / len_sq
        t = max(0, min(1, t))
        cx = ax + t * dx
        cy = ay + t * dy
        return {"x": cx, "y": cy, "dist": math.hypot(px - cx, py - cy), "t": t}

    def _snap_door_to_edge(self, door_x, door_y):
        best_dist = float('inf')
        best_point = None
        best_node_a = None
        best_node_b = None
        visited = set()

        for node_id, neighbors in self.adj.items():
            node_a = self.nodes[node_id]
            if node_a.get("type") in ["door", "stairs"]:
                continue

            for neighbor in neighbors:
                v = neighbor["to"]
                node_b = self.nodes[v]
                if node_b.get("type") in ["door", "stairs"]:
                    continue

                edge_key = tuple(sorted((node_id, v)))
                if edge_key in visited:
                    continue
                visited.add(edge_key)

                proj = self._project_point_on_segment(door_x, door_y, node_a["x"], node_a["y"], node_b["x"], node_b["y"])
                if proj["dist"] < best_dist:
                    best_dist = proj["dist"]
                    best_point = {"x": proj["x"], "y": proj["y"]}
                    best_node_a = node_id
                    best_node_b = v

        return {"point": best_point, "dist": best_dist, "edgeNodeA": best_node_a, "edgeNodeB": best_node_b}

    def _split_edge(self, node_a, node_b, snap_id):
        s_node = self.nodes[snap_id]
        a_node = self.nodes[node_a]
        b_node = self.nodes[node_b]

        w_as = math.hypot(s_node["x"] - a_node["x"], s_node["y"] - a_node["y"])
        w_sb = math.hypot(b_node["x"] - s_node["x"], b_node["y"] - s_node["y"])

        self.adj[node_a] = [e for e in self.adj[node_a] if e["to"] != node_b]
        self.adj[node_b] = [e for e in self.adj[node_b] if e["to"] != node_a]

        self.adj[node_a].append({"to": snap_id, "weight": w_as, "accessible": True})
        self.adj[snap_id].append({"to": node_a, "weight": w_as, "accessible": True})
        self.adj[snap_id].append({"to": node_b, "weight": w_sb, "accessible": True})
        self.adj[node_b].append({"to": snap_id, "weight": w_sb, "accessible": True})

    def _auto_snap_doors(self):
        manually_connected = set()
        for edge in self.nav_graph.get("edges", []):
            if "__" in edge["from"]: manually_connected.add(edge["from"])
            if "__" in edge["to"]: manually_connected.add(edge["to"])

        for door_node_id, door_node in list(self.nodes.items()):
            if door_node.get("type") not in ["door", "stairs"]:
                continue
            if door_node_id in manually_connected:
                continue

            snap = self._snap_door_to_edge(door_node["x"], door_node["y"])
            if not snap["point"] or snap["dist"] > 15:
                continue

            snap_id = f"{door_node_id}_snap"
            self.nodes[snap_id] = {
                "x": snap["point"]["x"],
                "y": snap["point"]["y"],
                "type": "snap",
                "corridorId": self.nodes[snap["edgeNodeA"]].get("corridorId")
            }

            door_to_snap = math.hypot(door_node["x"] - snap["point"]["x"], door_node["y"] - snap["point"]["y"])
            self.adj[snap_id] = []
            self.adj[door_node_id].append({"to": snap_id, "weight": door_to_snap, "accessible": True})
            self.adj[snap_id].append({"to": door_node_id, "weight": door_to_snap, "accessible": True})

            self._split_edge(snap["edgeNodeA"], snap["edgeNodeB"], snap_id)

    def get_node_for_room(self, room_id):
        room = next((r for r in self.map_data if r["id"] == room_id), None)
        if not room or not room.get("doors"):
            return None
        return f"{room_id}__{room['doors'][0]['id']}"

    def find_path(self, from_room_id: str, to_room_id: str, accessible: bool = False):
        if not self._built:
            self.build_graph()

        start_node = self.get_node_for_room(from_room_id)
        end_node = self.get_node_for_room(to_room_id)

        if not start_node or not end_node:
            return None

        if start_node == end_node:
            return self._build_result([start_node])

        goal = self.nodes[end_node]

        def h(node_id):
            n = self.nodes[node_id]
            return math.hypot(n["x"] - goal["x"], n["y"] - goal["y"])

        open_set = []
        heapq.heappush(open_set, (h(start_node), start_node))
        g_score = {start_node: 0}
        came_from = {}
        closed_set = set()

        while open_set:
            f, current = heapq.heappop(open_set)

            if current == end_node:
                return self._reconstruct_path(came_from, end_node)

            if current in closed_set:
                continue
            closed_set.add(current)

            for edge in self.adj.get(current, []):
                neighbor = edge["to"]
                if neighbor in closed_set:
                    continue
                if accessible and not edge["accessible"]:
                    continue

                tentative_g = g_score[current] + edge["weight"]
                if tentative_g < g_score.get(neighbor, float('inf')):
                    g_score[neighbor] = tentative_g
                    came_from[neighbor] = current
                    heapq.heappush(open_set, (tentative_g + h(neighbor), neighbor))

        return None

    def _reconstruct_path(self, came_from, end_node):
        path = [end_node]
        current = end_node
        while current in came_from:
            current = came_from[current]
            path.insert(0, current)
        return self._build_result(path)

    def _string_pull(self, node_ids):
        if len(node_ids) <= 2:
            return node_ids

        result = [node_ids[0]]
        anchor = 0

        while anchor < len(node_ids) - 1:
            farthest_direct = anchor + 1
            for probe in range(anchor + 2, len(node_ids)):
                if self._can_skip_between(node_ids, anchor, probe):
                    farthest_direct = probe
                else:
                    break
            result.append(node_ids[farthest_direct])
            anchor = farthest_direct

        return result

    def _can_skip_between(self, node_ids, from_idx, to_idx):
        n_a = self.nodes[node_ids[from_idx]]
        n_b = self.nodes[node_ids[to_idx]]
        
        dx = n_b["x"] - n_a["x"]
        dy = n_b["y"] - n_a["y"]
        length = math.hypot(dx, dy)
        if length == 0: return True

        for i in range(from_idx + 1, to_idx):
            n_c = self.nodes[node_ids[i]]
            cross = abs((n_c["x"] - n_a["x"]) * dy - (n_c["y"] - n_a["y"]) * dx) / length
            if cross > 1.0: return False

        corridor_a = n_a.get("corridorId")
        corridor_b = n_b.get("corridorId")
        if corridor_a and corridor_b and corridor_a == corridor_b:
            return True

        for i in range(from_idx + 1, to_idx):
            n_c = self.nodes[node_ids[i]]
            if not n_c.get("corridorId"):
                return False
        return True

    def _build_result(self, node_ids):
        pulled_ids = self._string_pull(node_ids)
        points = [{"x": self.nodes[id_]["x"], "y": self.nodes[id_]["y"], "id": id_} for id_ in pulled_ids]

        distance = 0
        for i in range(1, len(points)):
            distance += math.hypot(points[i]["x"] - points[i-1]["x"], points[i]["y"] - points[i-1]["y"])

        distance_meters = distance * METERS_PER_UNIT
        time_seconds = distance_meters / WALK_SPEED_MPS

        return {
            "nodeIds": pulled_ids,
            "points": points,
            "distanceMeters": round(distance_meters),
            "estimatedTime": self._format_time(time_seconds),
            "steps": self._generate_steps(pulled_ids)
        }

    def _generate_steps(self, node_ids):
        if len(node_ids) < 2:
            return []

        steps = []
        # Step 1: Leave room
        start_node = self.nodes[node_ids[0]]
        if start_node.get("roomId"):
            room = next((r for r in self.map_data if r["id"] == start_node["roomId"]), None)
            label = room["label"] if room else start_node["roomId"]
            steps.append({"text": f"اخرج من {label}", "icon": "🚪"})

        # Mid steps
        last_angle = None
        for i in range(1, len(node_ids) - 1):
            prev = self.nodes[node_ids[i-1]]
            curr = self.nodes[node_ids[i]]
            nxt = self.nodes[node_ids[i+1]]

            angle1 = math.atan2(curr["y"] - prev["y"], curr["x"] - prev["x"])
            angle2 = math.atan2(nxt["y"] - curr["y"], nxt["x"] - curr["x"])
            turn = ((angle2 - angle1) * 180 / math.pi + 540) % 360 - 180

            if abs(turn) > 35:
                if turn > 0:
                    steps.append({"text": "انعطف يساراً في الممر", "icon": "↩️"})
                else:
                    steps.append({"text": "انعطف يميناً في الممر", "icon": "↪️"})
            elif last_angle is None or abs(turn) <= 35:
                curr_node = self.nodes[node_ids[i]]
                if curr_node.get("type") == "waypoint" and i == len(node_ids) // 2:
                    steps.append({"text": "أكمل السير في الممر", "icon": "🚶"})
            
            last_angle = angle2

        if len(steps) == 1:
            steps.append({"text": "امشِ في الممر", "icon": "🚶"})

        # Last step
        end_node = self.nodes[node_ids[-1]]
        if end_node.get("roomId"):
            room = next((r for r in self.map_data if r["id"] == end_node["roomId"]), None)
            label = room["label"] if room else end_node["roomId"]
            steps.append({"text": f"ادخل {label}", "icon": "📍"})

        return steps

    def _format_time(self, seconds):
        if seconds < 60: return "أقل من دقيقة"
        mins = round(seconds / 60)
        if mins == 1: return "دقيقة واحدة"
        if mins == 2: return "دقيقتان"
        if mins <= 10: return f"{mins} دقائق"
        return f"{mins} دقيقة"
