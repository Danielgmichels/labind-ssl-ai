import math
import heapq
from typing import List, Tuple, Dict, Any, Optional

from navigation.interfaces import IPathPlanner
from navigation.factory import register_path_planner


@register_path_planner("VG_ASTAR")
class PolygonalVisibilityGraphPlanner(IPathPlanner):
    """
    Grafo de Visibilidade Poligonal com Busca A* (VG + A*) para a RoboCup SSL.
    Baseline clássica determinística em planejamento de trajetória robótica (Lozano-Pérez & Wesley, 1979).

    Características:
    - Modela os robôs cilíndricos como polígonos regulares inflados (octógonos circunscritos de raio r_inflated).
    - Modela as áreas de defesa (forbidden_zones) como retângulos com margem de segurança.
    - Constrói o Grafo de Visibilidade conectando Start, Goal e vértices visíveis via recorte analítico de Cyrus-Beck e Liang-Barsky.
    - Utiliza o algoritmo A* com heurística euclidiana admissível h(n) = ||n - goal|| para encontrar a rota ótima.
    - Aplica pós-processamento de atalhos (shortcut pruning) para eliminar redundâncias colineares.
    """

    def __init__(
        self,
        robot_radius: float = 0.09,
        safety_margin: float = 0.13,
        num_vertices: int = 8
    ):
        self.robot_radius = robot_radius
        self.safety_margin = safety_margin
        self.num_vertices = num_vertices
        self.cos_pi_k = math.cos(math.pi / num_vertices)

    def plan(
        self,
        start_pos: Tuple[float, float],
        goal_pos: Tuple[float, float],
        obstacles: List[Dict[str, Any]],
        forbidden_zones: List[Dict[str, float]]
    ) -> List[Tuple[float, float]]:
        """
        Calcula rota livre de colisão conectando start_pos a goal_pos através do Grafo de Visibilidade Poligonal.
        """
        # 1. Extração e inflação de círculos
        circles = self._extract_inflated_circles(obstacles, goal_pos=goal_pos)

        # 2. Desatolamento inicial se start ou goal estiverem dentro de círculos ou zonas proibidas
        start = self._unstuck_point(start_pos, circles)
        goal = self._unstuck_point(goal_pos, circles, ref_point=start, is_goal=True)
        if forbidden_zones:
            start = self._project_point_out_of_zones(start, forbidden_zones)
            goal = self._project_point_out_of_zones(goal, forbidden_zones)

        # 3. Filtrar obstáculos relevantes no corredor delimitado por start e goal
        relevant_circles = self._filter_relevant_circles(start, goal, circles)
        polygons = [self._circle_to_polygon(c) for c in relevant_circles]

        zone_polys = []
        if forbidden_zones:
            zone_polys = [self._zone_to_polygon(z) for z in forbidden_zones]

        all_polys = polygons + zone_polys

        # 4. Checagem direta de linha de visada (Otimização O(N) para rotas desimpedidas)
        if not self._is_segment_blocked(start[0], start[1], goal[0], goal[1], all_polys, forbidden_zones):
            return [start, goal]

        if not all_polys and not forbidden_zones:
            return [start, goal]

        # 5. Construção do Grafo de Visibilidade Poligonal
        nodes, adj = self._build_visibility_graph(start, goal, polygons, zone_polys, forbidden_zones)

        # 6. Busca A* com Heurística Euclidiana
        path = self._astar_search(0, 1, nodes, adj)
        if not path:
            return [start]

        # 7. Atalho (shortcut pruning) para suavizar quinas desnecessárias
        if len(path) > 2:
            path = self._shortcut_path(path, all_polys, forbidden_zones)

        return path

    def _extract_inflated_circles(
        self,
        obstacles: List[Dict[str, Any]],
        goal_pos: Optional[Tuple[float, float]] = None
    ) -> List[Tuple[float, float, float]]:
        """Extrai coordenadas (cx, cy) e raio inflado para cada obstáculo."""
        circles = []
        for obs in obstacles:
            ox = float(obs.get('x', 0.0))
            oy = float(obs.get('y', 0.0))
            r = float(obs.get('radius', self.robot_radius))
            r_inflated = r + self.robot_radius + self.safety_margin

            # Redução de raio inflado caso a bola disputada/kickoff esteja adjacente ao obstáculo
            if goal_pos is not None:
                gx, gy = goal_pos
                dist_goal = math.hypot(ox - gx, oy - gy)
                if dist_goal < r_inflated + 0.05:
                    r_inflated = max(r + 0.01, dist_goal - 0.03)

            circles.append((ox, oy, r_inflated))
        return circles

    def _unstuck_point(
        self,
        p: Tuple[float, float],
        circles: List[Tuple[float, float, float]],
        ref_point: Optional[Tuple[float, float]] = None,
        is_goal: bool = False
    ) -> Tuple[float, float]:
        """Projeta o ponto para fora da borda do obstáculo caso comece sobreposto."""
        px, py = p
        for cx, cy, r in circles:
            dist = math.hypot(px - cx, py - cy)
            r_effective = r / self.cos_pi_k
            if dist < r_effective:
                if is_goal and dist >= (self.robot_radius + 0.01):
                    continue

                if dist > 1e-4:
                    nx = (px - cx) / dist
                    ny = (py - cy) / dist
                elif ref_point is not None:
                    rdx = px - ref_point[0]
                    rdy = py - ref_point[1]
                    rdist = math.hypot(rdx, rdy)
                    nx = rdx / rdist if rdist > 1e-4 else 1.0
                    ny = rdy / rdist if rdist > 1e-4 else 0.0
                else:
                    nx, ny = 1.0, 0.0

                px = cx + nx * (r_effective + 0.02)
                py = cy + ny * (r_effective + 0.02)
        return px, py

    def _project_point_out_of_zones(
        self,
        point: Tuple[float, float],
        forbidden_zones: List[Dict[str, float]],
        margin: Optional[float] = None
    ) -> Tuple[float, float]:
        """Projeta alvos dentro de áreas de defesa para margens externas seguras."""
        if margin is None:
            margin = self.robot_radius + self.safety_margin + 0.03

        px, py = point
        for zone in forbidden_zones:
            xmin, xmax = zone['xmin'], zone['xmax']
            ymin, ymax = zone['ymin'], zone['ymax']
            if (xmin <= px <= xmax) and (ymin <= py <= ymax):
                candidates = []
                if xmax >= 4.0:
                    candidates.append((xmin - margin, py))
                if xmin <= -4.0:
                    candidates.append((xmax + margin, py))
                candidates.append((px, ymax + margin))
                candidates.append((px, ymin - margin))

                best_pt = min(candidates, key=lambda c: (c[0] - px)**2 + (c[1] - py)**2)
                px = max(-5.80, min(5.80, best_pt[0]))
                py = max(-4.30, min(4.30, best_pt[1]))
        return (px, py)

    def _filter_relevant_circles(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float],
        circles: List[Tuple[float, float, float]]
    ) -> List[Tuple[float, float, float]]:
        """Filtra obstáculos dentro de um corredor ampliado em torno do segmento start-goal."""
        sx, sy = start
        gx, gy = goal
        min_x = min(sx, gx) - 1.2
        max_x = max(sx, gx) + 1.2
        min_y = min(sy, gy) - 1.2
        max_y = max(sy, gy) + 1.2

        relevant = []
        for c in circles:
            cx, cy, r = c
            if min_x <= cx <= max_x and min_y <= cy <= max_y:
                relevant.append(c)
        return relevant

    def _circle_to_polygon(self, circle: Tuple[float, float, float]) -> Dict[str, Any]:
        """Gera polígono regular circumscrito ao círculo inflado."""
        cx, cy, r = circle
        k = self.num_vertices
        r_poly = r / self.cos_pi_k
        verts = []
        for i in range(k):
            ang = 2.0 * math.pi * i / k
            verts.append((cx + r_poly * math.cos(ang), cy + r_poly * math.sin(ang)))

        return self._compile_polygon(verts, cx=cx, cy=cy, r_in=r, r_out=r_poly, is_circle=True)

    def _zone_to_polygon(self, zone: Dict[str, float]) -> Dict[str, Any]:
        """Converte a zona proibida retangular em um polígono convexo de 4 vértices."""
        margin = self.robot_radius + self.safety_margin
        xmin = max(-5.80, min(5.80, zone['xmin'] - margin))
        xmax = max(-5.80, min(5.80, zone['xmax'] + margin))
        ymin = max(-4.30, min(4.30, zone['ymin'] - margin))
        ymax = max(-4.30, min(4.30, zone['ymax'] + margin))

        verts = [
            (xmin, ymin),
            (xmax, ymin),
            (xmax, ymax),
            (xmin, ymax)
        ]
        return self._compile_polygon(verts, is_circle=False)

    def _compile_polygon(
        self,
        raw_verts: List[Tuple[float, float]],
        cx: float = 0.0,
        cy: float = 0.0,
        r_in: float = 0.0,
        r_out: float = 0.0,
        is_circle: bool = False
    ) -> Dict[str, Any]:
        """Pré-processa dados do polígono para cálculo de visibilidade e colisão em alta performance."""
        k = len(raw_verts)
        min_x = min(p[0] for p in raw_verts)
        max_x = max(p[0] for p in raw_verts)
        min_y = min(p[1] for p in raw_verts)
        max_y = max(p[1] for p in raw_verts)

        verts_data = []
        for i in range(k):
            vx, vy = raw_verts[i]
            prev_x, prev_y = raw_verts[(i - 1) % k]
            next_x, next_y = raw_verts[(i + 1) % k]
            e_in_x = vx - prev_x
            e_in_y = vy - prev_y
            e_out_x = next_x - vx
            e_out_y = next_y - vy
            verts_data.append((vx, vy, e_in_x, e_in_y, e_out_x, e_out_y))

        edges_data = []
        for i in range(k):
            x1, y1 = raw_verts[i]
            x2, y2 = raw_verts[(i + 1) % k]
            nx = -(y2 - y1)
            ny = x2 - x1
            c_const = -(x1 * nx + y1 * ny)
            edges_data.append((nx, ny, c_const))

        return {
            'verts': verts_data,
            'min_x': min_x,
            'max_x': max_x,
            'min_y': min_y,
            'max_y': max_y,
            'cx': cx,
            'cy': cy,
            'r_in_sq': r_in * r_in,
            'r_out_sq': r_out * r_out,
            'is_circle': is_circle,
            'edges': edges_data,
            'num_verts': k
        }

    def _is_segment_blocked(
        self,
        x1: float, y1: float,
        x2: float, y2: float,
        polygons: List[Dict[str, Any]],
        forbidden_zones: List[Dict[str, float]],
        ignore_poly_idx: Optional[int] = None
    ) -> bool:
        """Verifica se o segmento entre (x1, y1) e (x2, y2) intercepta algum obstáculo ou zona proibida."""
        dx = x2 - x1
        dy = y2 - y1
        l2 = dx * dx + dy * dy
        if l2 < 1e-8:
            return False

        seg_min_x = x1 if x1 < x2 else x2
        seg_max_x = x2 if x1 < x2 else x1
        seg_min_y = y1 if y1 < y2 else y2
        seg_max_y = y2 if y1 < y2 else y1

        # 1. Checagem de polígonos de obstáculos
        for idx, poly in enumerate(polygons):
            if idx == ignore_poly_idx:
                continue

            # Bounding box test O(1)
            if (seg_max_x < poly['min_x'] or seg_min_x > poly['max_x'] or
                seg_max_y < poly['min_y'] or seg_min_y > poly['max_y']):
                continue

            # Se for obstáculo circular, filtra em tempo O(1) pela distância ao centro
            if poly['is_circle']:
                cx, cy = poly['cx'], poly['cy']
                t_proj = (cx - x1) * dx + (cy - y1) * dy
                if t_proj <= 0:
                    d2 = (cx - x1)**2 + (cy - y1)**2
                elif t_proj >= l2:
                    d2 = (cx - x2)**2 + (cy - y2)**2
                else:
                    d2 = (cx - (x1 + (t_proj / l2) * dx))**2 + (cy - (y1 + (t_proj / l2) * dy))**2

                if d2 >= poly['r_out_sq']:
                    continue
                if d2 < poly['r_in_sq'] - 1e-6:
                    return True

            # Recorte completo Cyrus-Beck
            if self._segment_crosses_poly(x1, y1, dx, dy, poly):
                return True

        # 2. Checagem de zonas proibidas (Liang-Barsky)
        for zone in forbidden_zones:
            if self._segment_intersects_box(x1, y1, x2, y2, dx, dy, zone):
                return True

        return False

    def _segment_crosses_poly(
        self,
        x1: float, y1: float,
        dx: float, dy: float,
        poly: Dict[str, Any]
    ) -> bool:
        """Algoritmo de recorte de Cyrus-Beck para segmentos em polígonos convexos."""
        t_enter = float('-inf')
        t_exit = float('inf')

        for nx, ny, c_const in poly['edges']:
            ci = x1 * nx + y1 * ny + c_const
            di = dx * nx + dy * ny

            if abs(di) < 1e-11:
                if ci <= 1e-7:
                    return False
            elif di > 0:
                t = -ci / di
                if t > t_enter:
                    t_enter = t
            else:
                t = -ci / di
                if t < t_exit:
                    t_exit = t

            if t_enter > t_exit + 1e-9:
                return False

        t0 = max(t_enter, 0.0)
        t1 = min(t_exit, 1.0)
        return (t1 - t0) > 1e-4

    def _segment_intersects_box(
        self,
        x1: float, y1: float,
        x2: float, y2: float,
        dx: float, dy: float,
        zone: Dict[str, float]
    ) -> bool:
        """Recorte de linha por Liang-Barsky sobre a caixa retangular da zona proibida."""
        margin = self.robot_radius
        xmin = zone['xmin'] - margin
        xmax = zone['xmax'] + margin
        ymin = zone['ymin'] - margin
        ymax = zone['ymax'] + margin

        p = [-dx, dx, -dy, dy]
        q = [x1 - xmin, xmax - x1, y1 - ymin, ymax - y1]

        u1 = 0.0
        u2 = 1.0

        for i in range(4):
            if abs(p[i]) < 1e-9:
                if q[i] < 0:
                    return False
            else:
                t = q[i] / p[i]
                if p[i] < 0:
                    if t > u1:
                        u1 = t
                else:
                    if t < u2:
                        u2 = t
                if u1 > u2:
                    return False

        return u2 >= 0.001 and u1 <= 0.999

    def _build_visibility_graph(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float],
        polygons: List[Dict[str, Any]],
        zone_polys: List[Dict[str, Any]],
        forbidden_zones: List[Dict[str, float]]
    ) -> Tuple[List[Tuple[float, float]], Dict[int, List[Tuple[int, float]]]]:
        """
        Gera o Grafo de Visibilidade conectando vértices visíveis.
        Retorna (nodes, adj).
        """
        nodes: List[Tuple[float, float]] = [start, goal]
        adj: Dict[int, List[Tuple[int, float]]] = {0: [], 1: []}

        all_polys = polygons + zone_polys
        v_registry = []

        node_id = 2
        for p_idx, poly in enumerate(all_polys):
            p_ids = []
            for vx, vy, e_in_x, e_in_y, e_out_x, e_out_y in poly['verts']:
                nid = node_id
                node_id += 1
                nodes.append((vx, vy))
                adj[nid] = []
                p_ids.append(nid)
                v_registry.append((vx, vy, e_in_x, e_in_y, e_out_x, e_out_y, p_idx, nid))

            # Conecta arestas perimétricas adjacentes do próprio polígono
            k = len(p_ids)
            for i in range(k):
                id1 = p_ids[i]
                id2 = p_ids[(i + 1) % k]
                x1, y1 = nodes[id1]
                x2, y2 = nodes[id2]
                if not self._is_segment_blocked(x1, y1, x2, y2, all_polys, forbidden_zones, ignore_poly_idx=p_idx):
                    d = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
                    adj[id1].append((id2, d))
                    adj[id2].append((id1, d))

        sx, sy = start
        gx, gy = goal

        # Conecta Start e Goal a todos os vértices visíveis
        for vx, vy, e_in_x, e_in_y, e_out_x, e_out_y, p_idx, nid in v_registry:
            # Start -> Vértice
            dx_s = vx - sx
            dy_s = vy - sy
            if not (e_in_x * (-dy_s) - e_in_y * (-dx_s) > 1e-6 and e_out_x * (-dy_s) - e_out_y * (-dx_s) > 1e-6):
                if not self._is_segment_blocked(sx, sy, vx, vy, all_polys, forbidden_zones):
                    d = math.sqrt(dx_s * dx_s + dy_s * dy_s)
                    adj[0].append((nid, d))
                    adj[nid].append((0, d))

            # Vértice -> Goal
            dx_g = gx - vx
            dy_g = gy - vy
            if not (e_in_x * dy_g - e_in_y * dx_g > 1e-6 and e_out_x * dy_g - e_out_y * dx_g > 1e-6):
                if not self._is_segment_blocked(vx, vy, gx, gy, all_polys, forbidden_zones):
                    d = math.sqrt(dx_g * dx_g + dy_g * dy_g)
                    adj[nid].append((1, d))
                    adj[1].append((nid, d))

        # Conecta pares de vértices de polígonos diferentes
        nv = len(v_registry)
        for i in range(nv):
            x1, y1, ein_x1, ein_y1, eout_x1, eout_y1, p1, id1 = v_registry[i]
            for j in range(i + 1, nv):
                x2, y2, ein_x2, ein_y2, eout_x2, eout_y2, p2, id2 = v_registry[j]
                if p1 == p2:
                    continue

                dx = x2 - x1
                dy = y2 - y1

                # Rejeição rápida se o raio apontar para o interior do polígono
                if ein_x1 * dy - ein_y1 * dx > 1e-6 and eout_x1 * dy - eout_y1 * dx > 1e-6:
                    continue
                if ein_x2 * (-dy) - ein_y2 * (-dx) > 1e-6 and eout_x2 * (-dy) - eout_y2 * (-dx) > 1e-6:
                    continue

                if not self._is_segment_blocked(x1, y1, x2, y2, all_polys, forbidden_zones):
                    d = math.sqrt(dx * dx + dy * dy)
                    adj[id1].append((id2, d))
                    adj[id2].append((id1, d))

        return nodes, adj

    def _astar_search(
        self,
        start_id: int,
        goal_id: int,
        nodes: List[Tuple[float, float]],
        adj: Dict[int, List[Tuple[int, float]]]
    ) -> List[Tuple[float, float]]:
        """Executa busca A* com heurística euclidiana sobre o grafo."""
        sx, sy = nodes[start_id]
        gx, gy = nodes[goal_id]

        h0 = math.sqrt((gx - sx)**2 + (gy - sy)**2)
        heap = [(h0, 0.0, start_id)]
        g_scores = {start_id: 0.0}
        came_from = {}

        reached_goal = False
        best_node = start_id
        best_h = h0

        while heap:
            f, g, u = heapq.heappop(heap)

            if u == goal_id:
                reached_goal = True
                break

            if g > g_scores.get(u, float('inf')):
                continue

            ux, uy = nodes[u]
            cur_h = math.sqrt((gx - ux)**2 + (gy - uy)**2)
            if cur_h < best_h:
                best_h = cur_h
                best_node = u

            for v, cost in adj.get(u, []):
                new_g = g + cost
                if new_g < g_scores.get(v, float('inf')):
                    g_scores[v] = new_g
                    came_from[v] = u
                    vx, vy = nodes[v]
                    h = math.sqrt((gx - vx)**2 + (gy - vy)**2)
                    heapq.heappush(heap, (new_g + h, new_g, v))

        target_node = goal_id if reached_goal else best_node
        curr = target_node
        rev_path = []
        while curr is not None:
            rev_path.append(nodes[curr])
            curr = came_from.get(curr)

        rev_path.reverse()
        return rev_path

    def _shortcut_path(
        self,
        path: List[Tuple[float, float]],
        polygons: List[Dict[str, Any]],
        forbidden_zones: List[Dict[str, float]]
    ) -> List[Tuple[float, float]]:
        """Pós-processamento guloso para suprimir waypoints desnecessários com visada direta."""
        if len(path) <= 2:
            return path

        compressed = [path[0]]
        curr_idx = 0
        n = len(path)

        while curr_idx < n - 1:
            next_idx = n - 1
            while next_idx > curr_idx + 1:
                p_c = path[curr_idx]
                p_n = path[next_idx]
                if not self._is_segment_blocked(p_c[0], p_c[1], p_n[0], p_n[1], polygons, forbidden_zones):
                    break
                next_idx -= 1

            compressed.append(path[next_idx])
            curr_idx = next_idx

        return compressed
