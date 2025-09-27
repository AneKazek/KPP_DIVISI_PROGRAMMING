use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use std::io::{self, Write};

const MAX_ENERGY: i32 = 1000;

#[derive(Clone)]
struct Edge {
    to: usize,
    length: i32,
    obstacle: i32,
}

#[derive(Clone)]
struct Graph {
    #[allow(dead_code)]
    _n: usize,
    name_to_id: HashMap<String, usize>,
    id_to_name: Vec<String>,
    adj: Vec<Vec<Edge>>,
    is_rest: Vec<bool>,
    is_charge: Vec<bool>,
}
impl Graph {
    fn new(n: usize) -> Self {
        let size = n + 1;
        Self {
            _n: n,
            name_to_id: HashMap::new(),
            id_to_name: vec![String::new(); size],
            adj: vec![vec![]; size],
            is_rest: vec![false; size],
            is_charge: vec![false; size],
        }
    }
    fn ensure_size(&mut self, id: usize) {
        let need = id + 1;
        if self.id_to_name.len() < need {
            self.id_to_name.resize(need, String::new());
        }
        if self.adj.len() < need {
            self.adj.resize(need, vec![]);
        }
        if self.is_rest.len() < need {
            self.is_rest.resize(need, false);
        }
        if self.is_charge.len() < need {
            self.is_charge.resize(need, false);
        }
    }
    fn get_id(&mut self, name: &str) -> usize {
        if let Some(&id) = self.name_to_id.get(name) {
            return id;
        }
        let id = self.name_to_id.len() + 1;
        self.name_to_id.insert(name.to_string(), id);
        self.ensure_size(id);
        self.id_to_name[id] = name.to_string();
        id
    }
    fn add_edge(&mut self, u: &str, v: &str, w: i32, o: i32) {
        let a = self.get_id(u);
        let b = self.get_id(v);
        self.ensure_size(a);
        self.ensure_size(b);
        self.adj[a].push(Edge { to: b, length: w, obstacle: o });
        self.adj[b].push(Edge { to: a, length: w, obstacle: o });
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct State {
    node: usize,
    minute_mod60: i32,
    hour_parity: i32,
    consumed: i32,
}

#[derive(Clone, Copy)]
struct ParentInfo {
    prev: State,
    prev_node: i32,      // -1 = start
    arrival_minute: i32, // minute when we reached current node
}

#[derive(Clone, Copy)]
struct HeapItem {
    energy: i32,
    minutes: i32,
    state: State,
}
impl PartialEq for HeapItem {
    fn eq(&self, other: &Self) -> bool {
        self.energy == other.energy && self.minutes == other.minutes
    }
}
impl Eq for HeapItem {}
impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for HeapItem {
    // min-heap (energy, then minutes)
    fn cmp(&self, other: &Self) -> Ordering {
        other.energy.cmp(&self.energy).then_with(|| other.minutes.cmp(&self.minutes))
    }
}

struct RobotNavigator<'a> {
    graph: &'a mut Graph,
    start_hour: i32,
    id_start: usize,
    id_target: usize,
}
impl<'a> RobotNavigator<'a> {
    fn new(graph: &'a mut Graph, hour: i32) -> Self {
        Self {
            graph,
            start_hour: hour,
            id_start: 0,
            id_target: 0,
        }
    }

    fn shortest_path(&mut self, start: &str, target: &str) -> bool {
        self.id_start = self.graph.get_id(start);
        self.id_target = self.graph.get_id(target);

        use std::collections::hash_map::Entry;

        let mut pq: BinaryHeap<HeapItem> = BinaryHeap::new();
        let mut best: HashMap<State, i32> = HashMap::new();
        let mut parent: HashMap<State, ParentInfo> = HashMap::new();

        let start_state = State {
            node: self.id_start,
            minute_mod60: 0,
            hour_parity: self.start_hour % 2,
            consumed: 0,
        };
        best.insert(start_state, 0);
        parent.insert(
            start_state,
            ParentInfo {
                prev: start_state,
                prev_node: -1,
                arrival_minute: 0,
            },
        );
        pq.push(HeapItem {
            energy: 0,
            minutes: 0,
            state: start_state,
        });

        let mut found = false;
        let mut goal_state = start_state;

        while let Some(HeapItem {
            energy: total_energy,
            minutes: total_minutes,
            state: st,
        }) = pq.pop()
        {
            if let Some(&be) = best.get(&st) {
                if be < total_energy {
                    continue;
                }
            }

            if st.node == self.id_target {
                found = true;
                goal_state = st;
                break;
            }

            // Recharge (free)
            if self.graph.is_charge[st.node] && st.consumed != 0 {
                let ns = State { consumed: 0, ..st };
                match best.entry(ns) {
                    Entry::Vacant(e) => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo { prev: st, prev_node: st.node as i32, arrival_minute: total_minutes },
                        );
                        pq.push(HeapItem { energy: total_energy, minutes: total_minutes, state: ns });
                    }
                    Entry::Occupied(mut e) if *e.get() > total_energy => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo { prev: st, prev_node: st.node as i32, arrival_minute: total_minutes },
                        );
                        pq.push(HeapItem { energy: total_energy, minutes: total_minutes, state: ns });
                    }
                    _ => {}
                }
            }

            // Rest to next hour boundary
            if self.graph.is_rest[st.node] {
                let mut to_next_hour = (60 - st.minute_mod60) % 60;
                if to_next_hour == 0 {
                    to_next_hour = 60;
                }
                let new_minutes = total_minutes + to_next_hour;
                let new_mod60 = (st.minute_mod60 + to_next_hour) % 60;
                let new_parity = 1 - st.hour_parity;
                let ns = State {
                    node: st.node,
                    minute_mod60: new_mod60,
                    hour_parity: new_parity,
                    consumed: st.consumed,
                };
                match best.entry(ns) {
                    Entry::Vacant(e) => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo { prev: st, prev_node: st.node as i32, arrival_minute: total_minutes },
                        );
                        pq.push(HeapItem { energy: total_energy, minutes: new_minutes, state: ns });
                    }
                    Entry::Occupied(mut e) if *e.get() > total_energy => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo { prev: st, prev_node: st.node as i32, arrival_minute: total_minutes },
                        );
                        pq.push(HeapItem { energy: total_energy, minutes: new_minutes, state: ns });
                    }
                    _ => {}
                }
            }

            // Traverse edges
            for e in &self.graph.adj[st.node] {
                let base_len = e.length + e.obstacle;
                let energy_cost = base_len;

                if st.consumed + energy_cost > MAX_ENERGY {
                    continue;
                }

                let time_cost = 2;
                let new_minutes = total_minutes + time_cost;
                let absolute_minutes = self.start_hour * 60 + new_minutes;
                let new_parity = (absolute_minutes / 60) % 2;
                let new_mod60 = new_minutes % 60;

                let mut new_consumed = st.consumed + energy_cost;
                if self.graph.is_charge[e.to] {
                    new_consumed = 0;
                }

                let new_total_energy = total_energy + energy_cost;
                let ns = State {
                    node: e.to,
                    minute_mod60: new_mod60,
                    hour_parity: new_parity,
                    consumed: new_consumed,
                };

                use std::collections::hash_map::Entry::*;
                match best.entry(ns) {
                    Vacant(ent) => {
                        ent.insert(new_total_energy);
                        parent.insert(
                            ns,
                            ParentInfo { prev: st, prev_node: st.node as i32, arrival_minute: new_minutes },
                        );
                        pq.push(HeapItem { energy: new_total_energy, minutes: new_minutes, state: ns });
                    }
                    Occupied(mut ent) if *ent.get() > new_total_energy => {
                        ent.insert(new_total_energy);
                        parent.insert(
                            ns,
                            ParentInfo { prev: st, prev_node: st.node as i32, arrival_minute: new_minutes },
                        );
                        pq.push(HeapItem { energy: new_total_energy, minutes: new_minutes, state: ns });
                    }
                    _ => {}
                }
            }
        }

        if !found {
            println!("Robot gagal dalam mencapai tujuan :(");
            return false;
        }

        // Reconstruct path
        let mut path: Vec<(usize, i32)> = Vec::new();
        let mut cur = goal_state;
        loop {
            let pi = parent[&cur];
            path.push((cur.node, pi.arrival_minute));
            if pi.prev_node == -1 {
                break;
            }
            cur = pi.prev;
        }
        path.reverse();

        println!("Total minimum energy: {}", best[&goal_state]);
        print!("Path: ");
        for (i, (node, _)) in path.iter().enumerate() {
            if i > 0 { print!(" -> "); }
            print!("{}", self.graph.id_to_name[*node]);
        }
        println!();
        println!("Arrival times:");
        for (node, minute) in path {
            println!("{} (minute {})", self.graph.id_to_name[node], minute);
        }
        true
    }
}

// ---------- I/O helpers (interaktif) ----------
fn prompt(prompt: &str) -> String {
    print!("{prompt}");
    io::stdout().flush().unwrap();
    let mut s = String::new();
    io::stdin().read_line(&mut s).unwrap();
    s.trim().to_string()
}
fn parse_pair_usize(s: &str) -> Option<(usize, usize)> {
    let mut it = s.split_whitespace();
    Some((it.next()?.parse().ok()?, it.next()?.parse().ok()?))
}

fn main() {
    // 1) N, M
    let (n, m) = loop {
        let line = prompt("Masukkan N M: ");
        if let Some(p) = parse_pair_usize(&line) {
            break p;
        }
        println!("Format salah. Contoh: 5 7");
    };
    let mut graph = Graph::new(n);

    // 2) M edges
    println!("Masukkan {m} baris edge (format: U V W O):");
    for i in 1..=m {
        let line = loop {
            let l = prompt(&format!("Edge {i}: "));
            if !l.is_empty() { break l; }
        };
        let mut it = line.split_whitespace();
        let u = it.next().expect("butuh U");
        let v = it.next().expect("butuh V");
        let w: i32 = it.next().expect("butuh W").parse().expect("W harus int");
        let o: i32 = it.next().expect("butuh O").parse().expect("O harus int");
        graph.add_edge(u, v, w, o);
    }

    // 3) S T
    let (s_name, t_name) = loop {
        let line = prompt("Masukkan S T: ");
        let mut it = line.split_whitespace();
        if let (Some(s), Some(t)) = (it.next(), it.next()) {
            break (s.to_string(), t.to_string());
        } else {
            println!("Format salah. Contoh: A Z");
        }
    };

    // 4) titik Rest
    {
        println!("Daftar titik Rest (pisah spasi, '-' jika tidak ada):");
        let line = prompt("> ");
        if line.trim() != "-" {
            for name in line.split_whitespace() {
                let id = graph.get_id(name);
                graph.ensure_size(id);
                if graph.is_rest.len() <= id { graph.is_rest.resize(id + 1, false); }
                graph.is_rest[id] = true;
            }
        }
    }

    // 5) titik Charge
    {
        println!("Daftar titik Charge (pisah spasi, '-' jika tidak ada):");
        let line = prompt("> ");
        if line.trim() != "-" {
            for name in line.split_whitespace() {
                let id = graph.get_id(name);
                graph.ensure_size(id);
                if graph.is_charge.len() <= id { graph.is_charge.resize(id + 1, false); }
                graph.is_charge[id] = true;
            }
        }
    }

    // 6) dua baris dummy (diabaikan)
    println!("Masukkan 2 baris dummy (akan diabaikan). Tekan Enter kalau kosong:");
    let _ = prompt("Dummy 1: ");
    let _ = prompt("Dummy 2: ");

    // 7) startHour
    let start_hour: i32 = loop {
        let line = prompt("Masukkan startHour (0-23): ");
        if let Ok(h) = line.parse::<i32>() { break h; }
        println!("Harus bilangan bulat 0..23");
    };

    let mut robot = RobotNavigator::new(&mut graph, start_hour);
    let _ok = robot.shortest_path(&s_name, &t_name);
}
