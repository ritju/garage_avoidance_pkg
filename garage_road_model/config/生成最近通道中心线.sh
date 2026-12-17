#!/usr/bin/env bash
# 在与机器人相同的 ROS_DOMAIN_ID 下运行；Ctrl-C 结束。
set -euo pipefail
# Python 实现随本脚本部署，可从任意目录执行。
emit_python() {
  cat <<'CENTERLINE_PYTHON'
#!/usr/bin/env python3
"""从最近的通道多边形生成测试用 /centerlines；启动后锁定通道。"""
import argparse
from collections import deque
from itertools import combinations
import math
import sys

import cv2
import numpy as np
from scipy import ndimage


def signed_distance(ring, point):
    # 局部坐标避免 OpenCV float32 在大地图坐标上损失精度，正值表示在内部。
    contour = np.asarray(ring - ring[0], dtype=np.float32)
    return cv2.pointPolygonTest(contour, tuple(map(float, point - ring[0])), True)


def orientation(a, b, points):
    d = b - a
    return d[..., 0] * (points - a)[..., 1] - d[..., 1] * (points - a)[..., 0]


def hits_edges(a, b, starts, ends):
    # 含顶点接触和共线重合。
    overlap = ((np.maximum(a, b) >= np.minimum(starts, ends) - 1e-9) &
               (np.maximum(starts, ends) >= np.minimum(a, b) - 1e-9)).all(axis=1)
    return bool(np.any(overlap & (orientation(a, b, starts) * orientation(a, b, ends) <= 0) &
                       (orientation(starts, ends, a) * orientation(starts, ends, b) <= 0)))


def valid_ring(points):
    ring = np.asarray(points, dtype=float)
    if ring.ndim != 2 or ring.shape[1] != 2 or not np.isfinite(ring).all():
        raise ValueError("通道顶点无效")
    ring = ring[np.r_[True, np.linalg.norm(np.diff(ring, axis=0), axis=1) > 1e-8]]
    if len(ring) > 1 and np.linalg.norm(ring[-1] - ring[0]) < 1e-8:
        ring = ring[:-1]
    if len(ring) < 3 or cv2.contourArea((ring-ring[0]).astype(np.float32)) < 1e-8:
        raise ValueError("通道多边形退化")
    ends = np.roll(ring, -1, axis=0)
    for i, (a, b) in enumerate(zip(ring, ends)):
        stop = len(ring) - (i == 0)
        if hits_edges(a, b, ring[i+2:stop], ends[i+2:stop]):
            raise ValueError("通道多边形自交")
    return ring


def inside_path(points, ring):
    ends = np.roll(ring, -1, axis=0)
    return (len(points) >= 2 and signed_distance(ring, points[0]) > 0 and
            all(not hits_edges(a, b, ring, ends) for a, b in zip(points, points[1:])))


def thin(mask):
    """Zhang–Suen 双子迭代，按八邻域查表保留连通骨架。"""
    bits = (np.arange(256)[:, None] >> np.arange(8)) & 1
    count = bits.sum(axis=1)
    transitions = ((bits == 0) & (np.roll(bits, -1, axis=1) == 1)).sum(axis=1)
    base = (count >= 2) & (count <= 6) & (transitions == 1)
    n, e, s, w = bits[:, 0], bits[:, 2], bits[:, 4], bits[:, 6]
    tables = [base & ~(n*e*s | e*s*w).astype(bool), base & ~(n*e*w | n*s*w).astype(bool)]
    kernel = np.array([[128, 1, 2], [64, 0, 4], [32, 16, 8]])
    while True:
        changed = False
        for table in tables:
            code = ndimage.correlate(mask, kernel, mode="constant")
            remove = (mask != 0) & table[code]
            if remove.any():
                mask[remove] = 0
                changed = True
        if not changed:
            return mask


def skeleton_tree(ring, resolution):
    edges = np.roll(ring, -1, axis=0) - ring
    axis = edges[np.argmax(np.linalg.norm(edges, axis=1))]
    axis = axis / np.linalg.norm(axis)
    basis = np.array([axis, [-axis[1], axis[0]]])
    local = (ring - ring[0]) @ basis.T
    size = np.ptp(local, axis=0)
    # 只栅格化选中通道。大场景自动放粗像素，限制内存。
    step = max(resolution, size.max()/4096, math.sqrt(size[0]*size[1]/1_000_000))
    origin = local.min(axis=0) - 3*step
    vertices = np.rint((local-origin)/step).astype(np.int32)
    mask = np.zeros(tuple((vertices.max(axis=0)+4)[::-1]), np.uint8)
    cv2.fillPoly(mask, [vertices], 1)
    pixels = set(zip(*np.nonzero(thin(mask))))
    if len(pixels) < 2:
        return {}, {}, step
    first = min(pixels)
    tree = {first: set()}
    todo = deque([first])
    while todo:
        r, c = v = todo.popleft()
        for dr, dc in ((0,1),(1,0),(0,-1),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)):
            u = (r+dr, c+dc)
            if u not in pixels or u in tree:
                continue
            if dr and dc and ((r+dr,c) in pixels or (r,c+dc) in pixels):
                continue
            tree[v].add(u)
            tree[u] = {v}
            todo.append(u)
    if len(tree) != len(pixels):
        raise ValueError("骨架断开，请降低 --resolution")
    # 去掉栅格化产生的几像素毛刺；按像素而非固定米数裁剪。
    for end in list(tree):
        if end not in tree or len(tree[end]) != 1:
            continue
        chain = [end]
        while len(chain) < 5:
            nxt = next(iter(tree[chain[-1]] - set(chain[-2:])), None)
            if nxt is None:
                break
            chain.append(nxt)
            if len(tree[nxt]) != 2:
                break
        if len(chain) <= 4 and len(tree[chain[-1]]) > 2:
            tree[chain[-1]].remove(chain[-2])
            for v in chain[:-1]:
                del tree[v]
    coords = {v: (np.array(v[::-1])*step + origin) @ basis + ring[0] for v in tree}
    return tree, coords, step


def route_between(tree, start, finish):
    parent = {start: None}
    todo = [start]
    while todo:
        node = todo.pop()
        if node == finish:
            path = []
            while node is not None:
                path.append(node)
                node = parent[node]
            return path[::-1]
        for other in tree[node]:
            if other not in parent:
                parent[other] = node
                todo.append(other)
    raise ValueError("两个端口之间没有骨架")


def extend_tip(points, ring, step, target):
    p = points[0].copy()
    radius = signed_distance(ring, p)
    distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    ref = np.flatnonzero(distances >= max(3*step, radius))
    direction = p - points[ref[0] if len(ref) else -1]
    if target is None:
        # 若近处有与通道近似垂直的平端口，延向端口中点，避免斜栅格尾端指向墙角。
        candidates = []
        for a, b in zip(ring, np.roll(ring, -1, axis=0)):
            edge = b-a
            width = np.linalg.norm(edge)
            mid = (a+b)/2
            gap = np.linalg.norm(mid-p)
            if width < max(radius, 3*step) or gap > width:
                continue
            idx = int(np.argmin(np.abs(distances - 0.65*width)))
            inner = points[idx]
            towards_cap = mid-inner
            length = np.linalg.norm(towards_cap)
            if (idx and width < 3.5*signed_distance(ring, inner)+step and
                    abs(edge @ towards_cap) < 0.45*width*length and
                    (p-inner) @ towards_cap > 0.45*distances[idx]*length):
                candidates.append((gap, mid))
        if candidates:
            _, target = min(candidates, key=lambda item: item[0])
    if target is not None:
        # 斜端口在像素图上偶尔留下朝墙角偏转的尾巴。用内侧骨架点
        # 连到端口中点；在凹弯道整段验证通过后才替换。
        idx = min(int(np.argmin(abs(distances - max(radius, np.linalg.norm(target-p))))),
                  len(points)//2)
        inner = points[idx]
        towards_cap = target-inner
        length = np.linalg.norm(towards_cap)
        if length > step:
            q = target - step*towards_cap/length
            if inside_path([inner, q], ring):
                points[:idx+1] = np.linspace(q, inner, idx+1)
                return
        direction = target-p
    length = np.linalg.norm(direction)
    if length <= step/4:
        return
    direction /= length
    reach = 2*radius if target is None else length
    for d in np.arange(step, reach+1e-8, step):
        q = p + d*direction
        if signed_distance(ring, q) <= step/2 or not inside_path([p, q], ring):
            break
        points[0] = q


def generate(ring, caps=None, *, branches="auto", resolution=0.08):
    tree, xy, step = skeleton_tree(ring, resolution)
    if not tree:
        if caps is not None and cv2.isContourConvex((ring-ring[0]).astype(np.float32)):
            # 短而近方形的凸通道可能缩成一个像素，已有端口时仍有明确方向。
            a, b = np.asarray(caps)
            length = np.linalg.norm(b-a)
            if length > step:
                inset = min(step, length/4) * (b-a)/length
                line = np.linspace(a+inset, b-inset, max(2, math.ceil(length/0.3)+1))
                if inside_path(line, ring):
                    return [line], step
        raise ValueError("骨架缩为一点，需提供有效端口或降低 --resolution")
    tips = sorted(v for v in tree if len(tree[v]) == 1)
    if len(tips) < 2:
        raise ValueError("骨架缺少端点")
    joins = {}
    main = None
    if caps is not None:
        chosen = []
        for cap in caps:
            # 端口须邻近骨架末端，避免隔着 U 形墙借用另一个端口。
            tip = min(tips, key=lambda v: np.linalg.norm(xy[v]-cap))
            distance = np.linalg.norm(xy[tip]-cap)
            # 保留一小段边界余量，检查末端到端口的连线没有穿墙。
            inner = xy[tip] + max(0., 1.-step/max(distance, step))*(cap-xy[tip])
            if not inside_path([xy[tip], inner], ring):
                raise ValueError("端口到骨架的连线越过通道边界")
            if distance > 2.5 * signed_distance(ring, xy[tip]) + 3*step:
                raise ValueError("端口与骨架末端不匹配")
            chosen.append(tip)
        if chosen[0] == chosen[1]:
            raise ValueError("两个端口对应同一个骨架末端")
        main = route_between(tree, *chosen)
        for a, v, b in zip(main, main[1:], main[2:]):
            joins[v, a], joins[v, b] = b, a

    for v, neighbors in tree.items():
        free = sorted(u for u in neighbors if (v, u) not in joins)
        if len(free) == 2 and len(neighbors) == 2:
            a, b = free
            joins[v, a], joins[v, b] = b, a
        elif len(free) >= 2:
            # 走一小段看切向，避免把栅格的台阶误认成转弯。
            directions = {}
            look = max(6*step, 2.5*signed_distance(ring, xy[v]))
            for u in free:
                prev, point, near = v, u, v
                while len(tree[point]) == 2 and np.linalg.norm(xy[point]-xy[v]) < look:
                    if np.linalg.norm(xy[point]-xy[v]) < 0.4*look:
                        near = point
                    prev, point = point, next(iter(tree[point]-{prev}))
                vec = xy[point] - xy[near]
                directions[u] = vec / np.linalg.norm(vec)
            while len(free) >= 2:
                pairs = sorted((math.degrees(math.acos(np.clip(directions[a] @ directions[b], -1, 1))), a,b)
                               for a,b in combinations(free, 2))
                angle, a, b = pairs[-1]
                alternatives = [deg for deg, x, y in pairs[:-1] if a in (x, y) or b in (x, y)]
                if angle < 140 or (alternatives and angle - max(alternatives) < 12):
                    if main is None:
                        raise ValueError("岔口方向不明确，请提供 --caps X1 Y1 X2 Y2 指定主路两端")
                    break
                joins[v, a], joins[v, b] = b, a
                free.remove(a)
                free.remove(b)

    paths = []
    used = set()
    for v in sorted(tree):
        for u in sorted(tree[v]):
            if (v, u) in joins or (v, u) in used:
                continue
            path = [v]
            a, b = v, u
            while b is not None:
                path.append(b)
                used.add((b, a))
                used.add((a, b))
                a, b = b, joins.get((b, a))
            paths.append(path)
    # 优先贯穿岔口的整条路；长支路不能单凭长度抢占 T 字主路。
    paths.sort(key=lambda p: (sum(len(tree[v]) > 2 for v in p[1:-1]),
                              sum(np.linalg.norm(xy[b]-xy[a]) for a,b in zip(p,p[1:]))),
               reverse=True)
    if main is not None:
        paths = [main] + [p for p in paths if {p[0],p[-1]} != {main[0],main[-1]}]
    if branches == "none":
        paths = paths[:1]
    lines = []
    for path in paths:
        raw = np.array([xy[v] for v in path])
        # 扩展平头通道的骨架末端到端口附近；只有完整线段在内部才接受。
        for end, points in ((path[0], raw), (path[-1], raw[::-1])):
            if end not in tips:
                continue
            target = None
            if main is not None and end in (main[0], main[-1]):
                target = caps[int(end == main[-1])]
            extend_tip(points, ring, step, target)
        # 简化后的每一整段都检查，凹角处若抄近路就退回原骨架。
        simple = cv2.approxPolyDP((raw-raw[0]).astype(np.float32), 1.5*step, False)
        simple = simple.reshape(-1,2).astype(float) + raw[0]
        if not inside_path(simple, ring):
            simple = raw
        if not inside_path(simple, ring):
            raise ValueError("骨架越出原多边形；请降低 --resolution")
        samples = []
        for a,b in zip(simple, simple[1:]):
            count = max(1, math.ceil(np.linalg.norm(b-a)/0.3))
            samples.extend(np.linspace(a, b, count, endpoint=False))
        lines.append(np.array([*samples, simple[-1]]))
    return lines, step


def cap_centers(cap_pair, ring, tolerance):
    centers = []
    for points in cap_pair:
        cap = np.asarray(points, dtype=float)
        if len(cap) < 2 or not np.isfinite(cap).all():
            return None
        # source_index 可能在换图后被复用；检查端口折线确实落在这份轮廓上。
        probes = np.vstack((cap, (cap[:-1]+cap[1:])/2))
        if any(abs(signed_distance(ring, p)) > tolerance for p in probes):
            return None
        lengths = np.linalg.norm(np.diff(cap, axis=0), axis=1)
        stations = np.r_[0, np.cumsum(lengths)]
        if stations[-1] <= 0:
            return None
        centers.append(tuple(np.interp(stations[-1]/2, stations, cap[:, k]) for k in (0, 1)))
    return tuple(centers)


def run():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.utilities import remove_ros_args
    from tf2_ros import Buffer, TransformListener, TransformException
    from garage_utils_msgs.msg import Polygons
    from capella_ros_msg.msg import LaneCenterPaths
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped
    try:
        from garage_utils_msgs.msg import RoadModelArray
    except ImportError:
        RoadModelArray = None

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--branches", choices=("auto", "none"), default="auto",
                        help="auto 发布主路和支路；none 只发布主路")
    parser.add_argument("--resolution", type=float, default=0.08, help="骨架栅格边长，单位米，默认 0.08")
    parser.add_argument("--caps", type=float, nargs=4, metavar=("X1", "Y1", "X2", "Y2"),
                        help="覆盖自动主路选择，指定两个端口中点的地图坐标")
    parser.add_argument("--frame", default="map", help="通道多边形所在的坐标系")
    parser.add_argument("--base-frame", default="base_link", help="机器人坐标系")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not np.isfinite(args.resolution) or args.resolution <= 0:
        parser.error("--resolution 必须为有限正数")
    if args.caps and not np.isfinite(args.caps).all():
        parser.error("--caps 坐标必须为有限值")

    def vertices(poly):
        return tuple((p.x, p.y) for p in poly.points)

    class CenterlineNode(Node):
        def __init__(self):
            super().__init__("nearest_corridor_centerlines")
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.create_publisher(LaneCenterPaths, "/centerlines", qos)
            self.create_subscription(Polygons, "/garage_polygons", self.polygons_received, qos)
            if RoadModelArray is not None:
                self.create_subscription(RoadModelArray, "/garage_road_models", self.models_received, qos)
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.geometry = None
            self.rings = {}
            self.models = {}
            self.selected = None
            self.last_inputs = None
            self.has_lines = False
            self.create_timer(0.25, self.refresh)
            self.get_logger().info("等待 /garage_polygons 和机器人 TF；选中通道后锁定。")

        def clear_lines(self):
            if self.has_lines:
                self.pub.publish(LaneCenterPaths())
                self.has_lines = False

        def polygons_received(self, msg):
            geometry = tuple(vertices(p) for p in msg.polygons)
            if geometry == self.geometry:
                return
            self.clear_lines()
            self.geometry = geometry
            self.selected = self.last_inputs = None
            self.rings = {}
            for i, points in enumerate(geometry):
                try:
                    self.rings[i] = valid_ring(points)
                except ValueError as exc:
                    self.get_logger().warning(f"跳过通道 {i}：{exc}")

        def models_received(self, msg):
            self.models = {r.source_index: (vertices(r.start_cap), vertices(r.end_cap))
                           for r in msg.roads} if msg.header.frame_id == args.frame else {}

        def refresh(self):
            if not self.rings:
                return
            if self.selected is None:
                try:
                    pos = self.buffer.lookup_transform(args.frame, args.base_frame,
                                                       rclpy.time.Time()).transform.translation
                except TransformException:
                    return
                point = np.array([pos.x, pos.y])
                if not np.isfinite(point).all():
                    return
                self.selected = min(self.rings, key=lambda i: max(0., -signed_distance(self.rings[i], point)))
                self.get_logger().info(f"机器人 ({pos.x:.2f}, {pos.y:.2f})，锁定通道 {self.selected}（下标从 0 开始）")
            ring = self.rings[self.selected]
            cap_pair = self.models.get(self.selected)
            inputs = (self.selected, None if args.caps else cap_pair)
            if self.last_inputs == inputs:
                return
            self.last_inputs = inputs
            caps = None
            method = "骨架连续方向"
            try:
                if args.caps:
                    caps = np.array(args.caps).reshape(2, 2)
                    if any(abs(signed_distance(ring, p)) > max(0.2, 2*args.resolution) for p in caps):
                        raise ValueError("--caps 应为所选通道两端边界上的中点")
                    method = "指定端口"
                elif cap_pair:
                    caps = cap_centers(cap_pair, ring, max(0.02, args.resolution/2))
                    if caps is not None:
                        method = "道路模型端口"
                try:
                    lines, step = generate(ring, caps, branches=args.branches, resolution=args.resolution)
                except ValueError as exc:
                    if caps is None or args.caps:
                        raise
                    self.get_logger().warning(f"道路模型端口不可用（{exc}），改用骨架")
                    method = "骨架连续方向"
                    lines, step = generate(ring, branches=args.branches, resolution=args.resolution)
                for i, other in self.rings.items():
                    if i != self.selected and any(inside_path(line, other) for line in lines):
                        raise ValueError(f"中心线同时落在通道 {self.selected} 和 {i} 中，归属不唯一")
            except ValueError as exc:
                self.clear_lines()
                self.get_logger().warning(f"通道 {self.selected} 无法生成中心线：{exc}")
                return

            msg = LaneCenterPaths()
            stamp = self.get_clock().now().to_msg()
            for line in lines:
                path = Path()
                path.header.frame_id, path.header.stamp = args.frame, stamp
                for i, (x, y) in enumerate(line):
                    dx, dy = line[min(i+1, len(line)-1)] - line[max(i-1, 0)]
                    yaw = math.atan2(dy, dx)
                    pose = PoseStamped()
                    pose.header = path.header
                    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                    path.poses.append(pose)
                msg.paths.append(path)
            self.pub.publish(msg)
            self.has_lines = True
            self.get_logger().info(f"通道 {self.selected} 发布 {len(lines)} 条中心线，"
                                   f"第 1 条为主路（{method}），栅格 {step:.3f} m。")

    rclpy.init()
    node = CenterlineNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run()
CENTERLINE_PYTHON
}

# 场景启动器已经在容器中加载了本轮工作区和 DDS 配置。
if [[ "${1:-}" == --in-container ]]; then
  shift
  emit_python | python3 - "$@"
  exit
fi

container="${AVOID_TEST_CONTAINER:-capella-ros-core-1}"
script="$(docker exec "$container" mktemp /tmp/garage_centerlines.XXXXXX.py)"
cleanup() {
  docker exec "$container" bash -c '
    if [[ -s "$1.pid" ]]; then
      read -r pid < "$1.pid"
      if [[ -r "/proc/$pid/cmdline" ]] && tr "\0" "\n" < "/proc/$pid/cmdline" | grep -Fxq -- "$1"; then
        kill -TERM "$pid" 2>/dev/null || true
      fi
    fi
    rm -f -- "$1" "$1.pid"
  ' _ "$script" || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
emit_python | docker exec -i "$container" bash -c 'cat > "$1"' _ "$script"
opts=()
if [[ -n "${ROS_DOMAIN_ID:-}" ]]; then opts+=(-e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"); fi
if [[ -n "${ROS_LOCALHOST_ONLY:-}" ]]; then opts+=(-e "ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"); fi
docker exec "${opts[@]}" "$container" bash -c '
  set -e
  echo "$$" > "$1.pid"
  source /opt/ros/humble/setup.bash
  if [[ -f /capella/setup.bash ]]; then source /capella/setup.bash; fi
  if [[ -f /root/avoid_complex_ws/install/setup.bash ]]; then
    source /root/avoid_complex_ws/install/setup.bash
  elif [[ -f /opt/avoidance/install/local_setup.bash ]]; then
    source /opt/avoidance/install/local_setup.bash
  fi
  exec python3 "$@"
' _ "$script" "$@" &
wait "$!"
