use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use std::io::{self, Read};

enum TargetList {
    Rest,
    Charge,
}


const MAX_ENERGY: i32 = 1000;

#[derive(Clone)]
struct Edge {
    to: usize,
    length: i32,
    obstacle: i32,
}

#[derive(Clone)]
struct Graph {
    n: usize,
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
            n,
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
    arrival_minute: i32, // minute at which we reached current node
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
    // Reverse for min-heap: smaller energy first, then smaller minutes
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

            // Recharge (no time, no energy cost)
            if self.graph.is_charge[st.node] && st.consumed != 0 {
                let ns = State { consumed: 0, ..st };
                match best.entry(ns) {
                    Entry::Vacant(e) => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo {
                                prev: st,
                                prev_node: st.node as i32,
                                arrival_minute: total_minutes,
                            },
                        );
                        pq.push(HeapItem {
                            energy: total_energy,
                            minutes: total_minutes,
                            state: ns,
                        });
                    }
                    Entry::Occupied(mut e) if *e.get() > total_energy => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo {
                                prev: st,
                                prev_node: st.node as i32,
                                arrival_minute: total_minutes,
                            },
                        );
                        pq.push(HeapItem {
                            energy: total_energy,
                            minutes: total_minutes,
                            state: ns,
                        });
                    }
                    _ => {}
                }
            }

            // Rest to next hour (advance to the top of next hour)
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
                            ParentInfo {
                                prev: st,
                                prev_node: st.node as i32,
                                arrival_minute: total_minutes,
                            },
                        );
                        pq.push(HeapItem {
                            energy: total_energy,
                            minutes: new_minutes,
                            state: ns,
                        });
                    }
                    Entry::Occupied(mut e) if *e.get() > total_energy => {
                        e.insert(total_energy);
                        parent.insert(
                            ns,
                            ParentInfo {
                                prev: st,
                                prev_node: st.node as i32,
                                arrival_minute: total_minutes,
                            },
                        );
                        pq.push(HeapItem {
                            energy: total_energy,
                            minutes: new_minutes,
                            state: ns,
                        });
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

                match best.entry(ns) {
                    Entry::Vacant(ent) => {
                        ent.insert(new_total_energy);
                        parent.insert(
                            ns,
                            ParentInfo {
                                prev: st,
                                prev_node: st.node as i32,
                                arrival_minute: new_minutes,
                            },
                        );
                        pq.push(HeapItem {
                            energy: new_total_energy,
                            minutes: new_minutes,
                            state: ns,
                        });
                    }
                    Entry::Occupied(mut ent) if *ent.get() > new_total_energy => {
                        ent.insert(new_total_energy);
                        parent.insert(
                            ns,
                            ParentInfo {
                                prev: st,
                                prev_node: st.node as i32,
                                arrival_minute: new_minutes,
                            },
                        );
                        pq.push(HeapItem {
                            energy: new_total_energy,
                            minutes: new_minutes,
                            state: ns,
                        });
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
            if i > 0 {
                print!(" -> ");
            }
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

fn read_non_empty_line(lines: &mut std::str::Lines<'_>) -> Option<String> {
    while let Some(l) = lines.next() {
        let s = l.trim();
        if !s.is_empty() {
            return Some(s.to_string());
        }
    }
    None
}

fn parse_usize_pair(s: &str) -> Option<(usize, usize)> {
    let mut it = s.split_whitespace();
    let n = it.next()?.parse().ok()?;
    let m = it.next()?.parse().ok()?;
    Some((n, m))
}

fn main() {
    // Baca seluruh stdin supaya bisa campur token & baris dengan aman
    let mut input = String::new();
    io::stdin().read_to_string(&mut input).unwrap();
    let mut lines = input.lines();

    // Output prompt yang sama seperti versi C++ (opsional; bisa dihapus bila perlu)
    println!("N x M:");

    // 1) N, M
    let (n, m) = loop {
        if let Some(line) = read_non_empty_line(&mut lines) {
            if let Some((n, m)) = parse_usize_pair(&line) {
                break (n, m);
            }
        } else {
            eprintln!("Input habis saat membaca N M");
            return;
        }
    };

    println!("======PLAY=====");

    let mut graph = Graph::new(n);

    // 2) M edges: u v w o
    for _ in 0..m {
        let line = match read_non_empty_line(&mut lines) {
            Some(s) => s,
            None => {
                eprintln!("Kurang baris edge");
                return;
            }
        };
        let mut it = line.split_whitespace();
        let u = it.next().unwrap();
        let v = it.next().unwrap();
        let w: i32 = it.next().unwrap().parse().unwrap();
        let o: i32 = it.next().unwrap().parse().unwrap();
        graph.add_edge(u, v, w, o);
    }

    // 3) S T
    let (s_name, t_name) = {
        let line = match read_non_empty_line(&mut lines) {
            Some(s) => s,
            None => {
                eprintln!("Kurang baris untuk S T");
                return;
            }
        };
        let mut it = line.split_whitespace();
        let s = it.next().unwrap().to_string();
        let t = it.next().unwrap().to_string();
        (s, t)
    };

    // Helper untuk list: tanda "-" artinya kosongkan seluruh marker
    let mut read_list_into = |graph: &mut Graph, target_type: Option<TargetList>| {
        let line = read_non_empty_line(&mut lines).unwrap_or_else(|| String::new());
        let toks: Vec<&str> = line.split_whitespace().collect();

        if toks.len() == 1 && toks[0] == "-" {
            let target = match target_type {
                Some(TargetList::Rest) => Some(&mut graph.is_rest),
                Some(TargetList::Charge) => Some(&mut graph.is_charge),
                None => None,
            };
            if let Some(mark) = target {
                for v in mark.iter_mut() {
                    *v = false;
                }
            }
            return;
        }

        for name in toks {
            if name == "-" {
                let target = match target_type {
                    Some(TargetList::Rest) => Some(&mut graph.is_rest),
                    Some(TargetList::Charge) => Some(&mut graph.is_charge),
                    None => None,
                };
                if let Some(mark) = target {
                    for v in mark.iter_mut() {
                        *v = false;
                    }
                }
                return;
            }
            let id = graph.get_id(name);
            graph.ensure_size(id);
            let target = match target_type {
                Some(TargetList::Rest) => Some(&mut graph.is_rest),
                Some(TargetList::Charge) => Some(&mut graph.is_charge),
                None => None,
            };
            if let Some(mark) = target {
                if mark.len() <= id {
                    mark.resize(id + 1, false);
                }
                mark[id] = true;
            }
        }
    };

    // 4) Rest points
    read_list_into(&mut graph, Some(TargetList::Rest));
    // 5) Charge points
    read_list_into(&mut graph, Some(TargetList::Charge));
    // 6) Dummy lines (diabaikan)
    read_list_into(&mut graph, None);
    read_list_into(&mut graph, None);

    // 7) startHour
    let start_hour: i32 = loop {
        if let Some(line) = read_non_empty_line(&mut lines) {
            if let Ok(x) = line.trim().parse::<i32>() {
                break x;
            }
        } else {
            eprintln!("Kurang startHour");
            return;
        }
    };

    let mut robot = RobotNavigator::new(&mut graph, start_hour);
    robot.shortest_path(&s_name, &t_name);
}
    