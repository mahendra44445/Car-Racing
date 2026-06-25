from flask import Flask, render_template, request, jsonify, redirect, url_for
import heapq
from collections import deque
import math
import time

app = Flask(__name__, template_folder='templates')

DEFAULT_TRACK = [
    ["S", ".", ".", "#", "."],
    [".", "#", ".", ".", "."],
    [".", ".", ".", "#", "."],
    ["#", ".", "#", ".", "."],
    [".", ".", ".", ".", "F"]
]
current_track = [row[:] for row in DEFAULT_TRACK]

# ─────────────────────────────────────────────
#  HELPERS
# ─────────────────────────────────────────────
def find_points(t):
    start = goal = None
    for i in range(len(t)):
        for j in range(len(t[0])):
            if t[i][j] == "S": start = (i, j)
            if t[i][j] == "F": goal  = (i, j)
    return start, goal

def neighbors(x, y, rows, cols, t):
    for dx, dy in [(-1,0),(1,0),(0,-1),(0,1)]:
        nx, ny = x+dx, y+dy
        if 0 <= nx < rows and 0 <= ny < cols and t[nx][ny] != "#":
            yield nx, ny

def heuristic(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

# ─────────────────────────────────────────────
#  SEARCH ALGORITHMS  (with timing)
# ─────────────────────────────────────────────
def bfs(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    q = deque([(start, [start])])
    visited, traversal = set(), []
    while q:
        (x,y), path = q.popleft()
        if (x,y) in visited: continue
        visited.add((x,y)); traversal.append([x,y])
        if (x,y) == goal: return [list(p) for p in path], traversal
        for nx, ny in neighbors(x,y,len(t),len(t[0]),t):
            q.append(((nx,ny), path+[(nx,ny)]))
    return [], traversal

def dfs(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    stack = [(start, [start])]
    visited, traversal = set(), []
    while stack:
        (x,y), path = stack.pop()
        if (x,y) in visited: continue
        visited.add((x,y)); traversal.append([x,y])
        if (x,y) == goal: return [list(p) for p in path], traversal
        for nx, ny in neighbors(x,y,len(t),len(t[0]),t):
            stack.append(((nx,ny), path+[(nx,ny)]))
    return [], traversal

def ucs(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    pq = [(0, start, [start])]
    visited, traversal = set(), []
    while pq:
        cost,(x,y),path = heapq.heappop(pq)
        if (x,y) in visited: continue
        visited.add((x,y)); traversal.append([x,y])
        if (x,y) == goal: return [list(p) for p in path], traversal
        for nx, ny in neighbors(x,y,len(t),len(t[0]),t):
            heapq.heappush(pq,(cost+1,(nx,ny),path+[(nx,ny)]))
    return [], traversal

def astar(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    pq = [(heuristic(start,goal), 0, start, [start])]
    visited, traversal = set(), []
    while pq:
        est,cost,(x,y),path = heapq.heappop(pq)
        if (x,y) in visited: continue
        visited.add((x,y)); traversal.append([x,y])
        if (x,y) == goal: return [list(p) for p in path], traversal
        for nx, ny in neighbors(x,y,len(t),len(t[0]),t):
            g = cost+1; f = g + heuristic((nx,ny), goal)
            heapq.heappush(pq,(f, g, (nx,ny), path+[(nx,ny)]))
    return [], traversal

def ida_star(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    bound = heuristic(start, goal)
    traversal = []
    def search(path, g, bound):
        node = path[-1]; f = g + heuristic(node, goal)
        traversal.append(list(node))
        if f > bound: return f, None
        if node == goal: return f, path
        mn = float("inf")
        for nx, ny in neighbors(node[0], node[1], len(t), len(t[0]), t):
            if (nx,ny) not in path:
                nb, res = search(path+[(nx,ny)], g+1, bound)
                if res: return nb, res
                mn = min(mn, nb)
        return mn, None
    while True:
        bound, res = search([start], 0, bound)
        if res: return [list(p) for p in res], traversal
        if bound == float("inf"): return [], traversal

def greedy(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    pq = [(heuristic(start, goal), start, [start])]
    visited, traversal = set(), []
    while pq:
        h, (x,y), path = heapq.heappop(pq)
        if (x,y) in visited: continue
        visited.add((x,y)); traversal.append([x,y])
        if (x,y) == goal: return [list(p) for p in path], traversal
        for nx, ny in neighbors(x,y,len(t),len(t[0]),t):
            if (nx,ny) not in visited:
                heapq.heappush(pq,(heuristic((nx,ny),goal),(nx,ny),path+[(nx,ny)]))
    return [], traversal

def iterative_deepening_dfs(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols = len(t), len(t[0])
    traversal = []
    def dls(node, depth, path, visited):
        traversal.append(list(node))
        if node == goal: return path
        if depth == 0: return None
        for nx,ny in neighbors(node[0],node[1],rows,cols,t):
            if (nx,ny) not in visited:
                visited.add((nx,ny))
                result = dls((nx,ny), depth-1, path+[(nx,ny)], visited)
                visited.remove((nx,ny))
                if result: return result
        return None
    for depth in range(1, rows*cols+1):
        result = dls(start, depth, [start], {start})
        if result: return [list(p) for p in result], traversal
    return [], traversal

# ─────────────────────────────────────────────
#  CSP ALGORITHMS
# ─────────────────────────────────────────────
def csp_backtrack(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols = len(t), len(t[0])
    traversal = []
    def backtrack(path, visited_set):
        current = path[-1]; traversal.append(list(current))
        if current == goal: return path
        domain = [(nx,ny) for nx,ny in neighbors(current[0],current[1],rows,cols,t) if (nx,ny) not in visited_set]
        domain.sort(key=lambda n: len([(nx2,ny2) for nx2,ny2 in neighbors(n[0],n[1],rows,cols,t)
                                        if (nx2,ny2) not in visited_set and (nx2,ny2)!=current]))
        for nxt in domain:
            visited_set.add(nxt)
            result = backtrack(path+[nxt], visited_set)
            if result is not None: return result
            visited_set.remove(nxt)
        return None
    result = backtrack([start], {start})
    return ([list(p) for p in result] if result else []), traversal

def csp_forward_check(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols = len(t), len(t[0])
    traversal = []
    def goal_reachable(current, visited_set):
        q = deque([current]); seen = set(visited_set)
        while q:
            node = q.popleft()
            if node == goal: return True
            for nx,ny in neighbors(node[0],node[1],rows,cols,t):
                if (nx,ny) not in seen: seen.add((nx,ny)); q.append((nx,ny))
        return False
    def rem(node, vs): return len([(nx,ny) for nx,ny in neighbors(node[0],node[1],rows,cols,t) if (nx,ny) not in vs])
    def deg(node, vs): return sum(1 for nx,ny in neighbors(node[0],node[1],rows,cols,t) if (nx,ny) not in vs)
    def lcv(nxt, vs):  return sum(1 for nx2,ny2 in neighbors(nxt[0],nxt[1],rows,cols,t) if (nx2,ny2) not in (vs|{nxt}))
    def backtrack(path, vs):
        current = path[-1]; traversal.append(list(current))
        if current == goal: return path
        domain = [(nx,ny) for nx,ny in neighbors(current[0],current[1],rows,cols,t) if (nx,ny) not in vs]
        domain.sort(key=lambda n: (rem(n,vs), -deg(n,vs), heuristic(n,goal)))
        domain.sort(key=lambda n: -lcv(n,vs))
        for nxt in domain:
            vs.add(nxt)
            if goal_reachable(nxt, vs):
                result = backtrack(path+[nxt], vs)
                if result is not None: return result
            vs.remove(nxt)
        return None
    result = backtrack([start], {start})
    return ([list(p) for p in result] if result else []), traversal

def min_conflicts(t, max_steps=500):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols = len(t), len(t[0])
    traversal = []
    current = start; path = [start]; visited_mc = {start}
    for _ in range(max_steps):
        if current == goal: return [list(p) for p in path], traversal
        ns = list(neighbors(current[0],current[1],rows,cols,t))
        if not ns: break
        def conflicts(n):
            c = 0
            if n in visited_mc: c += 3
            c += heuristic(n, goal)
            c -= len([x for x in neighbors(n[0],n[1],rows,cols,t) if x not in visited_mc])
            return c
        nxt = min(ns, key=conflicts)
        path.append(nxt); visited_mc.add(nxt); current = nxt; traversal.append(list(nxt))
    return ([list(p) for p in path] if current == goal else []), traversal


# ═══════════════════════════════════════════════════════════════
#  ADVERSARIAL ALGORITHMS — with Cutoff Test + Evaluation Fn
# ═══════════════════════════════════════════════════════════════

def evaluate_position(pos, goal, visited, rows, cols, t,
                      path_len=0, algo="minimax"):
    dist       = heuristic(pos, goal)
    e1         = -dist * 2.0
    free_nb    = [n for n in neighbors(pos[0], pos[1], rows, cols, t) if n not in visited]
    e2         = len(free_nb) * 0.6
    e3         = -path_len * 0.3
    cx, cy     = rows / 2.0, cols / 2.0
    centre_d   = abs(pos[0] - cx) + abs(pos[1] - cy)
    e4         = -centre_d * 0.15
    wall_count = sum(
        1 for dx, dy in [(-1,0),(1,0),(0,-1),(0,1)]
        if not (0 <= pos[0]+dx < rows and 0 <= pos[1]+dy < cols)
        or t[pos[0]+dx][pos[1]+dy] == "#"
    )
    e5         = -wall_count * 0.25
    score      = e1 + e2 + e3 + e4 + e5
    breakdown  = {
        "E1_proximity": round(e1, 3),
        "E2_mobility":  round(e2, 3),
        "E3_progress":  round(e3, 3),
        "E4_centrality":round(e4, 3),
        "E5_wall_pen":  round(e5, 3),
        "total":        round(score, 3),
    }
    return score, breakdown

def cutoff_test(pos, goal, depth, depth_limit, visited, rows, cols, t):
    if pos == goal:
        return True, "CT2_goal"
    if depth == 0:
        return True, "CT1_depth_limit"
    free = [n for n in neighbors(pos[0], pos[1], rows, cols, t) if n not in visited]
    if not free:
        return True, "CT3_dead_end"
    dist = heuristic(pos, goal)
    max_dist = rows + cols
    if dist <= max(1, max_dist * 0.10):
        return True, "CT4_quiescence"
    return False, None

def minimax_race(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols  = len(t), len(t[0])
    traversal   = []
    DEPTH_LIMIT = 4

    def minimax(pos, depth, is_max, visited, alpha, beta, path_len):
        traversal.append(list(pos))
        cut, reason = cutoff_test(pos, goal, depth, DEPTH_LIMIT, visited, rows, cols, t)
        if cut:
            if reason == "CT2_goal": return 200 - path_len
            score, _ = evaluate_position(pos, goal, visited, rows, cols, t, path_len, "minimax")
            return score
        ns = [n for n in neighbors(pos[0], pos[1], rows, cols, t) if n not in visited]
        if is_max:
            best = -math.inf
            for n in ns:
                visited.add(n)
                val = minimax(n, depth-1, False, visited, alpha, beta, path_len+1)
                visited.remove(n)
                best  = max(best, val); alpha = max(alpha, best)
                if beta <= alpha: break
            return best
        else:
            best = math.inf
            for n in ns:
                visited.add(n)
                val = minimax(n, depth-1, True, visited, alpha, beta, path_len+1)
                visited.remove(n)
                best = min(best, val); beta = min(beta, best)
                if beta <= alpha: break
            return best

    path = [start]; current = start; visited = {start}
    for _ in range(rows * cols):
        if current == goal: break
        ns = [n for n in neighbors(current[0], current[1], rows, cols, t) if n not in visited]
        if not ns: break
        best_val, best_n = -math.inf, ns[0]
        for n in ns:
            visited.add(n)
            val = minimax(n, DEPTH_LIMIT, False, visited, -math.inf, math.inf, len(path))
            visited.remove(n)
            if val > best_val: best_val, best_n = val, n
        path.append(best_n); visited.add(best_n); current = best_n
    return [list(p) for p in path], traversal

def alpha_beta(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols  = len(t), len(t[0])
    traversal   = []
    DEPTH_LIMIT = 6

    def ab_search(pos, depth, is_max, visited, alpha, beta, path_len):
        traversal.append(list(pos))
        cut, reason = cutoff_test(pos, goal, depth, DEPTH_LIMIT, visited, rows, cols, t)
        if cut:
            if reason == "CT2_goal": return 300 - path_len
            score, _ = evaluate_position(pos, goal, visited, rows, cols, t, path_len, "alpha_beta")
            return score
        ns = [n for n in neighbors(pos[0], pos[1], rows, cols, t) if n not in visited]
        ns_sorted = sorted(ns, key=lambda n: heuristic(n, goal), reverse=is_max)
        if is_max:
            best = -math.inf
            for n in ns_sorted:
                visited.add(n)
                val = ab_search(n, depth-1, False, visited, alpha, beta, path_len+1)
                visited.remove(n)
                best  = max(best, val); alpha = max(alpha, best)
                if beta <= alpha: break
            return best
        else:
            best = math.inf
            for n in ns_sorted:
                visited.add(n)
                val = ab_search(n, depth-1, True, visited, alpha, beta, path_len+1)
                visited.remove(n)
                best = min(best, val); beta = min(beta, best)
                if beta <= alpha: break
            return best

    path = [start]; current = start; visited = {start}
    for _ in range(rows * cols):
        if current == goal: break
        ns = [n for n in neighbors(current[0], current[1], rows, cols, t) if n not in visited]
        if not ns: break
        ns = sorted(ns, key=lambda n: heuristic(n, goal))
        best_val, best_n = -math.inf, ns[0]
        for n in ns:
            visited.add(n)
            val = ab_search(n, DEPTH_LIMIT, False, visited, -math.inf, math.inf, len(path))
            visited.remove(n)
            if val > best_val: best_val, best_n = val, n
        path.append(best_n); visited.add(best_n); current = best_n
    return [list(p) for p in path], traversal

def expectimax_race(t):
    start, goal = find_points(t)
    if not start or not goal: return [], []
    rows, cols  = len(t), len(t[0])
    traversal   = []
    DEPTH_LIMIT = 3

    def expectimax(pos, depth, is_max, visited, path_len):
        traversal.append(list(pos))
        cut, reason = cutoff_test(pos, goal, depth, DEPTH_LIMIT, visited, rows, cols, t)
        if cut:
            if reason == "CT2_goal": return 150 - path_len
            score, _ = evaluate_position(pos, goal, visited, rows, cols, t, path_len, "expectimax")
            return score
        ns = [n for n in neighbors(pos[0], pos[1], rows, cols, t) if n not in visited]
        if is_max:
            best = -math.inf
            for n in ns:
                visited.add(n)
                val = expectimax(n, depth-1, False, visited, path_len+1)
                visited.remove(n)
                best = max(best, val)
            return best
        else:
            if not ns:
                score, _ = evaluate_position(pos, goal, visited, rows, cols, t, path_len)
                return score
            total = 0.0
            for n in ns:
                visited.add(n)
                val = expectimax(n, depth-1, True, visited, path_len+1)
                visited.remove(n)
                total += val
            return total / len(ns)

    path = [start]; current = start; visited = {start}
    for _ in range(rows * cols):
        if current == goal: break
        ns = [n for n in neighbors(current[0], current[1], rows, cols, t) if n not in visited]
        if not ns: break
        best_val, best_n = -math.inf, ns[0]
        for n in ns:
            visited.add(n)
            val = expectimax(n, DEPTH_LIMIT, False, visited, len(path))
            visited.remove(n)
            if val > best_val: best_val, best_n = val, n
        path.append(best_n); visited.add(best_n); current = best_n
    return [list(p) for p in path], traversal


# ─────────────────────────────────────────────
#  ANALYSIS HELPERS
# ─────────────────────────────────────────────
def explain_constraints(t):
    rows, cols = len(t), len(t[0])
    path, _ = bfs(t)
    walls = sum(1 for r in t for c in r if c == "#")
    return [
        {"id":"C1","name":"No-wall","rule":"Path cells ≠ '#'","status":"active","detail":f"{walls} walls block movement"},
        {"id":"C2","name":"4-dir adjacency","rule":"up/down/left/right only","status":"active","detail":"Diagonal moves forbidden"},
        {"id":"C3","name":"All-Different","rule":"No cell appears twice","status":"active","detail":"Prevents cycles"},
        {"id":"C4","name":"Arc consistency","rule":"Goal reachable always","status":"satisfied" if path else "violated","detail":f"Path={len(path)}" if path else "Goal unreachable"},
        {"id":"C5","name":"Start fixed","rule":"First var = S","status":"satisfied","detail":""},
        {"id":"C6","name":"Goal fixed","rule":"Last var = F","status":"satisfied","detail":""},
    ]

def sat_check_track(t):
    rows, cols = len(t), len(t[0])
    open_cells = [(i,j) for i in range(rows) for j in range(cols) if t[i][j] != "#"]
    path, _ = bfs(t)
    sat = len(path) > 0
    return {"variables": len(open_cells), "satisfiable": sat, "model": "SAT" if sat else "UNSAT"}

def generate_schedule():
    subjects  = ["Math","Physics","CS","English","History","Biology"]
    teachers  = {"Prof A":["Math","Physics"],"Prof B":["CS","Math"],"Prof C":["English","History"],"Prof D":["Biology","Physics"]}
    rooms     = ["Room 1","Room 2","Room 3"]
    timeslots = ["Mon 9am","Mon 11am","Tue 9am","Tue 11am","Wed 9am","Wed 11am"]
    assignments, violations = [], []
    teacher_slots, room_slots = {}, {}
    for subj in subjects:
        eligible = [t for t,s in teachers.items() if subj in s]
        if not eligible: violations.append(f"No teacher for {subj}"); continue
        eligible.sort(key=lambda t: len(teacher_slots.get(t, set())))
        teacher = eligible[0]
        used_t = teacher_slots.get(teacher, set())
        free_slots = [s for s in timeslots if s not in used_t]
        if not free_slots: violations.append(f"{teacher} no free slot"); continue
        slot = free_slots[0]
        free_rooms = [r for r in rooms if slot not in room_slots.get(r, set())]
        if not free_rooms: violations.append(f"No room at {slot}"); continue
        room = free_rooms[0]
        teacher_slots.setdefault(teacher, set()).add(slot)
        room_slots.setdefault(room, set()).add(slot)
        assignments.append({"subject":subj,"teacher":teacher,"room":room,"slot":slot})
    return {"assignments": assignments, "violations": violations}

def multi_agent_analysis(a1, a2, p1, p2, t1, t2):
    def utility(p,t): return round(len(p)/max(len(t),1)*100,1) if p else 0
    u1=utility(p1,t1); u2=utility(p2,t2)
    winner = a1 if (len(p1)<len(p2) and p1) or not p2 else a2
    return {
        "agent1":{"algo":a1,"utility":u1,"path_len":len(p1),"explored":len(t1)},
        "agent2":{"algo":a2,"utility":u2,"path_len":len(p2),"explored":len(t2)},
        "winner": winner,
        "reasoning": f"{a1.upper()} utility={u1}% vs {a2.upper()} utility={u2}%."
    }

def run_algo_with_timing(algo_fn, track):
    """Run algorithm and return path, traversal, and execution time in ms."""
    t0 = time.perf_counter()
    path, trav = algo_fn(track)
    elapsed_ms = round((time.perf_counter() - t0) * 1000, 3)
    return path, trav, elapsed_ms

def get_algo_complexity(algo_key):
    """Return time/space complexity strings for each algorithm."""
    complexities = {
        "bfs":           {"time":"O(b^d)","space":"O(b^d)","notes":"b=branching,d=depth"},
        "dfs":           {"time":"O(b^m)","space":"O(bm)","notes":"m=max depth,memory efficient"},
        "ucs":           {"time":"O(b^(C*/ε))","space":"O(b^(C*/ε))","notes":"C*=opt cost,ε=min step"},
        "astar":         {"time":"O(b^d)","space":"O(b^d)","notes":"With admissible heuristic"},
        "ida":           {"time":"O(b^d)","space":"O(d)","notes":"Linear space, may re-expand"},
        "greedy":        {"time":"O(b^m)","space":"O(b^m)","notes":"Not optimal, fast in practice"},
        "iddfs":         {"time":"O(b^d)","space":"O(bd)","notes":"Optimal+complete like BFS"},
        "csp_bt":        {"time":"O(d^n)","space":"O(n)","notes":"n=variables,d=domain size"},
        "csp_fc":        {"time":"O(d^n)","space":"O(n)","notes":"FC prunes ~60% more branches"},
        "min_conflicts": {"time":"O(n·k)","space":"O(n)","notes":"k=iterations,fast for large CSPs"},
        "minimax":       {"time":"O(b^d)","space":"O(bd)","notes":"depth=4,exact adversarial"},
        "alpha_beta":    {"time":"O(b^(d/2))","space":"O(bd)","notes":"Best case with ordering"},
        "expectimax":    {"time":"O(b^d)","space":"O(bd)","notes":"depth=3,stochastic opponent"},
    }
    return complexities.get(algo_key, {"time":"O(?)", "space":"O(?)", "notes":""})


# ─────────────────────────────────────────────
#  ALGO MAP + INFO
# ─────────────────────────────────────────────
ALGO_MAP = {
    "bfs":bfs,"dfs":dfs,"ucs":ucs,"astar":astar,"ida":ida_star,"greedy":greedy,
    "csp_bt":csp_backtrack,"csp_fc":csp_forward_check,
    "min_conflicts":min_conflicts,"minimax":minimax_race,
    "alpha_beta":alpha_beta,"expectimax":expectimax_race,
    "iddfs":iterative_deepening_dfs,
}

ALGO_INFO = {
    "bfs":           {"name":"BFS",        "full":"Breadth-First Search",              "color":"#4da6ff","optimal":True, "complete":True, "group":"search"},
    "dfs":           {"name":"DFS",        "full":"Depth-First Search",                "color":"#39ff14","optimal":False,"complete":True, "group":"search"},
    "ucs":           {"name":"UCS",        "full":"Uniform Cost Search",               "color":"#cccccc","optimal":True, "complete":True, "group":"search"},
    "astar":         {"name":"A★",         "full":"A* Search",                         "color":"#ffd700","optimal":True, "complete":True, "group":"informed"},
    "ida":           {"name":"IDA★",       "full":"Iterative Deepening A*",            "color":"#df66ff","optimal":True, "complete":True, "group":"informed"},
    "greedy":        {"name":"Greedy",     "full":"Greedy Best-First",                 "color":"#ff6eb4","optimal":False,"complete":False,"group":"informed"},
    "iddfs":         {"name":"IDDFS",      "full":"Iterative Deepening DFS",           "color":"#88ffdd","optimal":True, "complete":True, "group":"informed"},
    "csp_bt":        {"name":"CSP-BT",     "full":"CSP Backtracking + MRV",            "color":"#ff9a44","optimal":False,"complete":True, "group":"csp"},
    "csp_fc":        {"name":"CSP-FC",     "full":"CSP Forward Checking + LCV",        "color":"#ff4400","optimal":False,"complete":True, "group":"csp"},
    "min_conflicts": {"name":"Min-Conf",   "full":"Min-Conflicts Local Search",        "color":"#00ffcc","optimal":False,"complete":False,"group":"csp"},
    "minimax":       {"name":"Minimax",    "full":"Minimax + Cutoff Test (depth 4)",   "color":"#ff3388","optimal":True, "complete":True, "group":"adversarial"},
    "alpha_beta":    {"name":"α-β Prune", "full":"Alpha-Beta + Cutoff Test (depth 6)","color":"#ff8800","optimal":True, "complete":True, "group":"adversarial"},
    "expectimax":    {"name":"Expectimax","full":"Expectimax + Cutoff Test (depth 3)", "color":"#ffaa00","optimal":False,"complete":True, "group":"adversarial"},
}

# ─────────────────────────────────────────────
#  ROUTES
# ─────────────────────────────────────────────

@app.route('/select')
def select_alias():
    return redirect(url_for('select_page'))

@app.route('/3d')
def standalone_3d_page():
    # Force old 3D button/page to open the upgraded Real City Drive mode.
    return redirect(url_for('real_drive_page'))

@app.route('/drive')
def drive_alias():
    return redirect(url_for('real_drive_page'))

@app.route('/realdriving')
def realdriving_alias():
    return redirect(url_for('real_drive_page'))

@app.route('/')
def select_page():
    global current_track
    algo1 = request.args.get("algo1", "astar")
    algo2 = request.args.get("algo2", "alpha_beta")
    if algo1 not in ALGO_MAP: algo1 = "astar"
    if algo2 not in ALGO_MAP: algo2 = "alpha_beta"
    path1, trav1, ms1 = run_algo_with_timing(ALGO_MAP[algo1], current_track)
    path2, trav2, ms2 = run_algo_with_timing(ALGO_MAP[algo2], current_track)
    return render_template(
        "index.html",
        algo1=algo1, algo2=algo2,
        algo_info=ALGO_INFO,
        algo_list=list(ALGO_MAP.keys()),
        car1_path=path1, trav1=trav1,
        car2_path=path2, trav2=trav2,
        track=current_track,
        ms1=ms1, ms2=ms2,
    )

@app.route('/get_paths', methods=['GET'])
def get_paths():
    global current_track
    algo1 = request.args.get("algo1", "astar")
    algo2 = request.args.get("algo2", "alpha_beta")
    if algo1 not in ALGO_MAP: algo1 = "astar"
    if algo2 not in ALGO_MAP: algo2 = "alpha_beta"
    p1, t1, ms1 = run_algo_with_timing(ALGO_MAP[algo1], current_track)
    p2, t2, ms2 = run_algo_with_timing(ALGO_MAP[algo2], current_track)
    return jsonify({
        "path1": p1, "trav1": t1,
        "path2": p2, "trav2": t2,
        "trav1_len": len(t1), "trav2_len": len(t2),
        "path1_len": len(p1), "path2_len": len(p2),
        "ms1": ms1, "ms2": ms2,
    })


@app.route('/real-drive')
def real_drive_page():
    algo1 = request.args.get("algo1", "astar")
    algo2 = request.args.get("algo2", "alpha_beta")
    if algo1 not in ALGO_MAP: algo1 = "astar"
    if algo2 not in ALGO_MAP: algo2 = "alpha_beta"
    return render_template(
        "real_drive.html",
        algo1=algo1, algo2=algo2,
        algo_info=ALGO_INFO,
        algo_list=list(ALGO_MAP.keys()),
    )

@app.route('/race')
def race_page():
    global current_track
    algo1 = request.args.get("algo1", "astar")
    algo2 = request.args.get("algo2", "alpha_beta")
    laps  = int(request.args.get("laps", 3))
    cam   = request.args.get("cam", "top")
    if algo1 not in ALGO_MAP: algo1 = "astar"
    if algo2 not in ALGO_MAP: algo2 = "alpha_beta"
    if laps not in [1, 3, 5]: laps = 3
    path1, trav1, ms1 = run_algo_with_timing(ALGO_MAP[algo1], current_track)
    path2, trav2, ms2 = run_algo_with_timing(ALGO_MAP[algo2], current_track)
    return render_template(
        "race.html",
        algo1=algo1, algo2=algo2,
        laps=laps, cam=cam,
        algo_info=ALGO_INFO,
        algo_list=list(ALGO_MAP.keys()),
        car1_path=path1, trav1=trav1,
        car2_path=path2, trav2=trav2,
        track=current_track,
        ms1=ms1, ms2=ms2,
    )

@app.route('/analysis')
def analysis_page():
    global current_track
    algo1 = request.args.get("algo1", "astar")
    algo2 = request.args.get("algo2", "alpha_beta")
    if algo1 not in ALGO_MAP: algo1 = "astar"
    if algo2 not in ALGO_MAP: algo2 = "alpha_beta"
    path1, trav1, ms1 = run_algo_with_timing(ALGO_MAP[algo1], current_track)
    path2, trav2, ms2 = run_algo_with_timing(ALGO_MAP[algo2], current_track)
    start, goal = find_points(current_track)
    rows, cols  = len(current_track), len(current_track[0])

    # Eval breakdown at start node
    _, bd1 = evaluate_position(start, goal, {start}, rows, cols, current_track, 0, algo1) if start and goal else ({}, {})
    _, bd2 = evaluate_position(start, goal, {start}, rows, cols, current_track, 0, algo2) if start and goal else ({}, {})

    # Complexities
    cx1 = get_algo_complexity(algo1)
    cx2 = get_algo_complexity(algo2)

    # All-algo benchmark
    benchmark = {}
    for key, fn in ALGO_MAP.items():
        try:
            p, tr, ms = run_algo_with_timing(fn, current_track)
            benchmark[key] = {
                "path_len": len(p), "nodes": len(tr), "ms": ms,
                "efficiency": round(len(p)/max(len(tr),1)*100,1) if p else 0,
                "found": len(p) > 0
            }
        except Exception:
            benchmark[key] = {"path_len":0,"nodes":0,"ms":0,"efficiency":0,"found":False}

    return render_template(
        "analysis.html",
        algo1=algo1, algo2=algo2,
        algo_info=ALGO_INFO,
        algo_list=list(ALGO_MAP.keys()),
        path1=path1, trav1=trav1,
        path2=path2, trav2=trav2,
        ms1=ms1, ms2=ms2,
        bd1=bd1, bd2=bd2,
        cx1=cx1, cx2=cx2,
        benchmark=benchmark,
        track=current_track,
        constraints=explain_constraints(current_track),
        sat=sat_check_track(current_track),
    )

@app.route('/path_stat')
def path_stat():
    global current_track
    algo1 = request.args.get("algo1", "astar")
    algo2 = request.args.get("algo2", "alpha_beta")
    if algo1 not in ALGO_MAP: algo1 = "astar"
    if algo2 not in ALGO_MAP: algo2 = "alpha_beta"
    p1, _, ms1 = run_algo_with_timing(ALGO_MAP[algo1], current_track)
    p2, _, ms2 = run_algo_with_timing(ALGO_MAP[algo2], current_track)
    return jsonify({"p1": len(p1), "p2": len(p2), "ms1": ms1, "ms2": ms2})

@app.route('/save_track', methods=['POST'])
def save_track():
    global current_track
    data = request.get_json()
    new_track = data.get("track")
    algo1 = data.get("algo1", "astar")
    algo2 = data.get("algo2", "alpha_beta")
    if not new_track: return jsonify({"error": "Invalid track"}), 400
    rows = len(new_track); cols = len(new_track[0]) if rows > 0 else 0
    if rows < 3 or cols < 3: return jsonify({"error": "Track too small (min 3×3)"}), 400
    starts = sum(1 for r in new_track for c in r if c == "S")
    goals  = sum(1 for r in new_track for c in r if c == "F")
    if starts != 1: return jsonify({"error": f"Need exactly 1 Start, found {starts}"}), 400
    if goals  != 1: return jsonify({"error": f"Need exactly 1 Finish, found {goals}"}), 400
    current_track = new_track
    p1, t1, ms1 = run_algo_with_timing(ALGO_MAP.get(algo1, astar), current_track)
    p2, t2, ms2 = run_algo_with_timing(ALGO_MAP.get(algo2, alpha_beta), current_track)
    return jsonify({"ok": True, "path1": p1, "trav1": t1, "path2": p2, "trav2": t2,
                    "rows": rows, "cols": cols, "ms1": ms1, "ms2": ms2})

@app.route('/reset_track', methods=['POST'])
def reset_track_endpoint():
    global current_track
    current_track = [row[:] for row in DEFAULT_TRACK]
    return jsonify({"ok": True, "track": current_track})

@app.route('/eval_breakdown', methods=['GET'])
def eval_breakdown():
    algo1 = request.args.get("algo1", "minimax")
    algo2 = request.args.get("algo2", "alpha_beta")
    start, goal = find_points(current_track)
    rows, cols  = len(current_track), len(current_track[0])
    if not start or not goal:
        return jsonify({"error": "Track has no start/goal"})
    _, bd1 = evaluate_position(start, goal, {start}, rows, cols, current_track, 0, algo1)
    _, bd2 = evaluate_position(start, goal, {start}, rows, cols, current_track, 0, algo2)
    cutoff_info = {
        "tests": [
            {"id":"CT1","name":"Depth Limit",   "desc":"Stop when search depth ≥ limit"},
            {"id":"CT2","name":"Terminal State", "desc":"Stop at goal — return win score"},
            {"id":"CT3","name":"Dead-End",        "desc":"No moves left — return eval score"},
            {"id":"CT4","name":"Quiescence",      "desc":"Distance ≤ 10% of grid — near-goal"},
        ],
        "depth_limits": {"minimax":4, "alpha_beta":6, "expectimax":3}
    }
    return jsonify({"algo1":{"name":algo1,"breakdown":bd1},
                    "algo2":{"name":algo2,"breakdown":bd2},
                    "cutoff":cutoff_info})

@app.route('/ai_chat', methods=['POST'])
def ai_chat():
    data  = request.get_json()
    msg   = data.get("message", "").lower().strip()
    algo1 = data.get("algo1", "astar")
    algo2 = data.get("algo2", "alpha_beta")
    p1    = data.get("path1_len", 0)
    p2    = data.get("path2_len", 0)
    t1    = data.get("trav1_len", 0)
    t2    = data.get("trav2_len", 0)

    replies = {
        ("cutoff","cut off","cut-off","terminal"):
            "Cutoff tests stop the search early: CT1=depth limit reached, CT2=goal found (terminal), CT3=dead-end (no moves), CT4=quiescence (within 10% Manhattan of goal). Without cutoffs, adversarial search would run forever!",
        ("eval","evaluation","heuristic function","score"):
            "The evaluation function has 5 components: E1 Proximity (-2×dist), E2 Mobility (+0.6 per free neighbour), E3 Progress (-0.3×path_len), E4 Centrality (-0.15×dist_to_centre), E5 Wall Penalty (-0.25 per adjacent wall). Higher score = better position.",
        ("e1","proximity","distance"):
            "E1 Proximity = -2.0 × Manhattan_distance(pos, goal). The biggest weight — being closer to the goal is the most important factor.",
        ("e2","mobility","freedom"):
            "E2 Mobility = +0.6 × free_neighbours. More unvisited neighbours means more future options — avoids dead-ends before they happen.",
        ("e3","progress","path length"):
            "E3 Progress = -0.3 × path_length_so_far. Shorter paths are preferred — penalises wandering.",
        ("e4","centrality","centre"):
            "E4 Centrality = -0.15 × dist_to_centre. Central cells tend to have more connections, so a small bonus encourages staying near the grid centre.",
        ("e5","wall","penalty"):
            "E5 Wall Penalty = -0.25 × adjacent_walls. Cells next to many walls have fewer escape routes — this term avoids corners and cul-de-sacs.",
        ("winner","win","faster","best","won"):
            (f"{'Car 1 ('+algo1.upper()+') wins with '+str(p1)+' steps vs '+str(p2)+'!' if 0<p1<p2 or p2==0 else 'Car 2 ('+algo2.upper()+') wins with '+str(p2)+' vs '+str(p1)+'!' if 0<p2<p1 or p1==0 else 'Tie! Both '+str(p1)+' steps.'}"),
        ("alpha","alpha-beta","pruning"):
            "Alpha-Beta (depth 6) uses cutoff tests + composite eval fn. Move ordering maximises β-cutoffs — up to 60% fewer nodes than Minimax at same depth!",
        ("minimax",):
            "Minimax (depth 4) uses cutoff tests CT1–CT4 and the 5-component eval fn. α-β Pruning goes deeper (depth 6) for a stronger search.",
        ("expectimax","stochastic","chance","expected"):
            "Expectimax (depth 3) models an unpredictable opponent via CHANCE nodes that average scores over all children instead of minimising.",
        ("bfs","breadth"):
            "BFS explores level by level — guaranteed shortest path, optimal for unit-cost grids. O(b^d) time and space.",
        ("astar","a*","a star"):
            "A* = g(n)+h(n) with Manhattan heuristic. Optimal and efficient — the gold standard for pathfinding. Only expands nodes inside the heuristic contour.",
        ("complexity","big o","time complexity"):
            f"Complexities: BFS O(b^d), DFS O(b^m), A* O(b^d), IDA* O(b^d) space O(d), α-β O(b^(d/2)) best case. Your current algos: {algo1.upper()} vs {algo2.upper()}.",
        ("peas","agent","environment"):
            "PEAS: Performance (path length, nodes explored), Environment (grid track with walls), Actuators (move N/S/E/W), Sensors (current cell, goal position). This is a fully observable, deterministic, discrete environment.",
        ("hello","hi","hey","help"):
            f"Hi! Ask about cutoff tests, eval function (E1–E5), PEAS, complexity, or how {algo1.upper()} vs {algo2.upper()} works!",
        ("efficiency","ratio","nodes"):
            f"Efficiency = path_len / nodes_explored. C1 ({algo1.upper()}): {p1}/{t1} = {round(p1/max(t1,1)*100,1)}%. C2 ({algo2.upper()}): {p2}/{t2} = {round(p2/max(t2,1)*100,1)}%.",
        ("csp","constraint"):
            "CSP models path-finding as: Variables=cells in path, Domain=free cells, Constraints=no walls, 4-adjacency, All-Different, goal-reachable. MRV picks the most constrained cell; LCV orders moves that eliminate fewest options.",
        ("admissible","consistent","heuristic"):
            "Manhattan distance is admissible (never overestimates true cost on a grid) and consistent (satisfies triangle inequality). This guarantees A* finds the optimal path.",
    }
    for keys, reply in replies.items():
        if any(k in msg for k in keys):
            return jsonify({"reply": reply})
    return jsonify({"reply": f"Topics: cutoff tests (CT1–CT4), eval fn (E1–E5), PEAS, complexity, A*, BFS, CSP, α-β, Minimax, Expectimax, admissibility. Racing {algo1.upper()} vs {algo2.upper()}. What would you like to know?"})

@app.route('/get_analysis', methods=['POST'])
def get_analysis():
    data  = request.get_json()
    algo1 = data.get("algo1","astar"); algo2 = data.get("algo2","alpha_beta")
    path1 = data.get("path1",[]); path2 = data.get("path2",[])
    trav1 = data.get("trav1",[]); trav2 = data.get("trav2",[])
    return jsonify({
        "constraints": explain_constraints(current_track),
        "sat":         sat_check_track(current_track),
        "schedule":    generate_schedule(),
        "agents":      multi_agent_analysis(algo1, algo2, path1, path2, trav1, trav2),
    })

if __name__ == "__main__":
    print("=" * 55)
    print("  AI RACE DUEL — Full Suite")
    print("  Selection:  http://localhost:5000/")
    print("  Race:       http://localhost:5000/race")
    print("  Analysis:   http://localhost:5000/analysis")
    print("  3D Race:    http://localhost:5000/3d")
    print("  Real Drive: http://localhost:5000/real-drive")
    print("=" * 55)
    app.run(debug=True)