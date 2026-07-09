#include <iostream>
#include <vector>
#include <unordered_map>
#include <limits>
#include <queue>
#include <tuple>
#include <set>
#include <memory>
#include <map>
#include <algorithm>
#include <iomanip>

using namespace std;

struct Label;

typedef tuple<int, int, double> ServicedEdges;
typedef pair<int, pair<int,int>> Extension;


typedef tuple<int, int, bool, bool> StateKey; 
typedef map<StateKey, vector<shared_ptr<Label>>> LabelList;

struct Label {
    int convoy_position;
    int service_position;
    double convoy_time;
    double service_time;
    double total_cost;
    set<ServicedEdges> serviced_edges;
    bool SV_term;
    bool delta;
    double h;
    double f;
    shared_ptr<Label> parent;

    Label(int cp, int sp, double ct, double st, double tc, set<ServicedEdges> se, bool svt, bool dlt, double he, double fv, shared_ptr<Label> prnt) {
        this->convoy_position = cp;
        this->service_position = sp;
        this->convoy_time = ct;
        this->service_time = st;
        this->total_cost = tc;
        this->serviced_edges = se;
        this->SV_term = svt;
        this->delta = dlt;
        this->h = he;
        this->f = fv;
        this->parent = prnt;
    }
};

struct compareLabels {
    bool operator()(const shared_ptr<Label>& a, const shared_ptr<Label>& b) const {
        return a->f > b->f; 
    }
};

struct Edge {
    bool exists;  
    double c_convoy;     
    double p_convoy;     
    double c_service;   
    double repair_time; 
    bool is_impedded;

    Edge() : exists(false), c_convoy(0.0), p_convoy(0.0), c_service(0.0), repair_time(0.0), is_impedded(false) {}
};

class Graph {
private:
    int num_vertices;
    vector<vector<Edge>> adjMatrix;
    vector<pair<int, int>> edges_list;
public:
    Graph (int vertices) {
        num_vertices = vertices;
        adjMatrix.resize(vertices, vector<Edge>(vertices));
    }
    
    void addEdge(int start, int end, double c_convoy, double p_convoy, double c_service, double repair_time, bool is_impedded) {
        if (start >= 0 && start < num_vertices && end >= 0 && end < num_vertices){
            adjMatrix[start][end].exists = true;
            adjMatrix[start][end].c_convoy = c_convoy;
            adjMatrix[start][end].p_convoy = p_convoy;
            adjMatrix[start][end].c_service = c_service;
            adjMatrix[start][end].repair_time = repair_time;
            adjMatrix[start][end].is_impedded = is_impedded;
            
            adjMatrix[end][start].exists = true;
            adjMatrix[end][start].c_convoy = c_convoy;
            adjMatrix[end][start].p_convoy = p_convoy;
            adjMatrix[end][start].c_service = c_service;
            adjMatrix[end][start].repair_time = repair_time;
            adjMatrix[end][start].is_impedded = is_impedded;

            if (is_impedded) {
                edges_list.push_back({start, end});
            }
        } else {
            cout << "Invalid edge between " << start << " and " << end << endl;
        }
    }
        
    int getNumVertices() const { return num_vertices; }
    Edge getEdge(int start, int end) const { return adjMatrix[start][end]; }
    vector<pair<int, int>> getEdgesList() const { return edges_list; }
};

// ================= HELPERS =================
double calculate_heuristic(const Graph& graph, int start, int end){
    int n = graph.getNumVertices();
    vector<double>dist(n, numeric_limits<double>::infinity());
    priority_queue<pair<double,int>, vector<pair<double, int>>, greater<pair<double,int>>> pq;
    dist[start] = 0.0;
    pq.push({0.0, start});
    while (!pq.empty()){
        double current_dist = pq.top().first;
        int current_vertex = pq.top().second;
        pq.pop();

        if (current_vertex == end) return dist[end];
        if(current_dist > dist[current_vertex]) continue;
        
        for(int v=0; v<n; v++){
            const Edge& edge = graph.getEdge(current_vertex, v);
            if (edge.exists){
                double new_dist = current_dist + edge.c_convoy;
                if(new_dist < dist[v]){
                    dist[v] = new_dist;
                    pq.push({new_dist,v});
                }
            }
        }
    }
    return dist[end];
}

double upper_bound(const Graph& graph, int start, int end){
    int n = graph.getNumVertices();
    vector<double> dist(n, numeric_limits<double>::infinity());
    priority_queue<pair<double,int>, vector<pair<double, int>>, greater<pair<double,int>>> pq;
    dist[start] = 0.0;
    pq.push({0.0, start});
    while (!pq.empty()){
        double current_dist = pq.top().first;
        int current_vertex = pq.top().second;
        pq.pop();

        if (current_vertex == end) return dist[end];
        if(current_dist > dist[current_vertex]) continue;
        
        for(int v=0; v<n; v++){
            const Edge& edge = graph.getEdge(current_vertex, v);
            if (edge.exists){
                double new_dist = edge.is_impedded ? (current_dist + edge.c_convoy + edge.p_convoy) : (current_dist + edge.c_convoy);
                if(new_dist < dist[v]){
                    dist[v] = new_dist;
                    pq.push({new_dist,v});
                }
            }
        }
    }
    return dist[end];
}

pair<double, int> sv_travel_time(const Graph& graph, int start, int target_u, int target_v){
    int n = graph.getNumVertices();
    vector<double> dist(n, numeric_limits<double>::infinity());
    priority_queue<pair<double,int>, vector<pair<double, int>>, greater<pair<double,int>>> pq;
    dist[start] = 0.0;
    pq.push({0.0, start});
    bool found_u = false, found_v = false;
    
    while (!pq.empty()){
        double current_dist = pq.top().first;
        int current_vertex = pq.top().second;
        pq.pop();
        
        if (current_vertex == target_u) found_u = true;
        if (current_vertex == target_v) found_v = true;
        if(found_u && found_v) break;
        if(current_dist > dist[current_vertex]) continue;
        
        for(int v=0; v<n; v++){
            const Edge& edge = graph.getEdge(current_vertex, v);
            if (edge.exists){
                double new_dist = edge.is_impedded ? (current_dist + edge.c_service + edge.repair_time) : (current_dist + edge.c_service);
                if(new_dist < dist[v]){
                    dist[v] = new_dist;
                    pq.push({new_dist,v});
                }
            }
        }
    }
    return (dist[target_u] < dist[target_v]) ? make_pair(dist[target_u], target_u) : make_pair(dist[target_v], target_v);
}

vector<pair<int,int>> get_impedded(const vector<pair<int,int>>& edges_list, const set<ServicedEdges>& serviced_edges){
    vector<pair<int, int>> impedded_edges;
    for (const auto& edge: edges_list){
         int u = edge.first;
         int v = edge.second;
         bool is_serviced = false;
         for (const auto& e: serviced_edges){
            if(get<0>(e) == u && get<1>(e) == v){
                is_serviced = true;
                break;
            }
         }
         if(!is_serviced) impedded_edges.push_back({u,v});
    }
    return impedded_edges;
}

vector<Extension> get_extensions(const Label& current_label , const Graph &graph){
    vector<Extension> extension;
    vector<pair<int, int>> edges_list = graph.getEdgesList();
    vector<pair<int, int>> impedded_edges = get_impedded(edges_list, current_label.serviced_edges);
    
    vector<pair<int,int>> service_moves;
    service_moves.push_back({-1, -1}); 
    if (!current_label.SV_term) {
        for (const auto& edge : impedded_edges) service_moves.push_back(edge);
    }

    vector<int> convoy_moves;
    int current_position = current_label.convoy_position;
    int n = graph.getNumVertices();
    
    if (current_label.delta) {
        for(int v=0; v<n; v++){
            const Edge& edge = graph.getEdge(current_position, v);
            if(edge.exists){
                if (current_label.parent != nullptr && v == current_label.parent->convoy_position) continue;
                
                bool is_service = false;
                for (const auto& se: current_label.serviced_edges){
                    if(get<0>(se) == current_position && get<1>(se) == v){
                        is_service = true;
                        break;
                    }
                }
                if(is_service) convoy_moves.push_back(v);
            }
        } 
        if (!current_label.SV_term) {
            convoy_moves.push_back(current_position);
        }   
    } else {
        bool meet_unserviced = false;
        for(int v=0; v<n; v++){
            const Edge& edge = graph.getEdge(current_position, v);
            if(edge.exists){
                if (current_label.parent != nullptr && v == current_label.parent->convoy_position) continue;
                
                convoy_moves.push_back(v);
                if(edge.is_impedded){
                    bool is_serviced = false;
                    for(const auto& se: current_label.serviced_edges){
                        if(get<0>(se) == current_position && get<1>(se) == v){
                            is_serviced = true;
                        }
                    }
                    if(!is_serviced) meet_unserviced = true;
                }
            }
        }
        if (meet_unserviced && !current_label.SV_term) {
            convoy_moves.push_back(current_position); 
        }
    }

    for (int c_move : convoy_moves) {
        for (const auto& s_move : service_moves) {
            extension.push_back({c_move, s_move});
        }
    }
    return extension;
}

shared_ptr <Label> ref(shared_ptr <Label> current_label, const Extension& extension, const Graph& graph){
    int nxt_convoy_node = extension.first;
    int target_u = extension.second.first;
    int target_v = extension.second.second;
    
    int new_i = nxt_convoy_node;
    int new_j = current_label->service_position;
    double new_convoy_time = current_label->convoy_time;
    double new_service_time = current_label->service_time;
    set<ServicedEdges> new_serviced_edges = current_label->serviced_edges;
    bool new_SV_term = current_label->SV_term;
    bool new_delta = false;

    if(target_u == -1){
        new_SV_term = true;
    } else {
        const Edge& edge = graph.getEdge(target_u, target_v);
        pair<double,int> service_arrival = sv_travel_time(graph, current_label->service_position, target_u, target_v);
        new_service_time = current_label->service_time + service_arrival.first + edge.repair_time;
        new_serviced_edges.insert({target_u, target_v, new_service_time});
        new_serviced_edges.insert({target_v, target_u, new_service_time});
        new_j = (service_arrival.second == target_u) ? target_v : target_u;
    }

    if(nxt_convoy_node == current_label->convoy_position){
        new_delta = true;
        new_convoy_time = current_label->convoy_time;
    } else {
        const Edge& edge = graph.getEdge(current_label->convoy_position, nxt_convoy_node);  
        if(!edge.is_impedded){
            new_convoy_time = current_label->convoy_time + edge.c_convoy;
        } else {
            bool is_fixed = false;
            double s_e = 0.0;
            for(auto const& fixed_edge : new_serviced_edges){
                if(get<0>(fixed_edge) == current_label->convoy_position && get<1>(fixed_edge) == nxt_convoy_node){
                    is_fixed = true;
                    s_e = get<2>(fixed_edge);
                    break;
                }
            }
            if(is_fixed){
                double time_to_cross = max(current_label->convoy_time, s_e);
                new_convoy_time = time_to_cross + edge.c_convoy;
            } else {
                new_convoy_time = current_label->convoy_time + edge.c_convoy + edge.p_convoy;
            }
        }
     }
     
     double delta_T = new_convoy_time - current_label->convoy_time;
     double delta_tau = new_service_time - current_label->service_time;
     double new_total_cost = current_label->total_cost + delta_T + delta_tau;
     
     return make_shared<Label>(
        new_i, new_j, new_convoy_time, new_service_time, new_total_cost, new_serviced_edges, new_SV_term, new_delta, 0.0, 0.0, current_label
    );
}

bool is_non_dominated(shared_ptr<Label> new_label, const LabelList& D) {
    StateKey coords = {new_label->convoy_position, new_label->service_position, new_label->delta, new_label->SV_term};
    if (D.find(coords) == D.end()) return true;

    for (const auto& old_label : D.at(coords)) {
        if (old_label->convoy_time <= new_label->convoy_time && old_label->service_time <= new_label->service_time) {
            bool serviced_edges_dominates = true;
            for (const auto& new_edge : new_label->serviced_edges) {
                int u = get<0>(new_edge), v = get<1>(new_edge);
                double s_e_new = get<2>(new_edge);
                bool found_earlier = false;
                for (const auto& old_edge : old_label->serviced_edges) {
                    if (get<0>(old_edge) == u && get<1>(old_edge) == v) {
                        if (get<2>(old_edge) <= s_e_new) found_earlier = true;
                        break;
                    }
                }
                if (!found_earlier) {
                    serviced_edges_dominates = false;
                    break;
                }
            }
            if (serviced_edges_dominates) return false; 
        }
    }
    return true; 
}

void print_path(shared_ptr<Label> goal) {
    vector<shared_ptr<Label>> path;
    shared_ptr<Label> curr = goal;
    while (curr != nullptr) {
        path.push_back(curr);
        curr = curr->parent;
    }
    reverse(path.begin(), path.end());

    cout << "\n=== OPTIMAL RESCUE PATH FOUND ===\n";
    for (auto const& lab : path) {
        cout << "Convoy @ Node " << lab->convoy_position 
             << " | JCB @ Node " << lab->service_position 
             << " | Time: " << fixed << setprecision(2) << lab->convoy_time << " mins"
             << (lab->delta ? " (WAITING)" : "") << endl;
    }
}

void gpla_star(const Graph& graph, int start_convoy, int start_service, int destination){
    double UB = upper_bound(graph, start_convoy, destination);
    double heuristic = calculate_heuristic(graph, start_convoy, destination);
    
    shared_ptr<Label> start_label = make_shared<Label>(start_convoy, start_service, 0.0, 0.0, 0.0, set<ServicedEdges>(), false, false, heuristic, heuristic, nullptr);
    priority_queue<shared_ptr<Label>, vector<shared_ptr<Label>>, compareLabels> L_open;
    LabelList D;
    
    vector<double> h_cache(graph.getNumVertices(), -1.0);
    h_cache[start_convoy] = heuristic;

    L_open.push(start_label);
    D[{start_convoy, start_service, false, false}].push_back(start_label);
    
    while(!L_open.empty()){
        shared_ptr<Label> current_label = L_open.top();
        L_open.pop();

        if(current_label->convoy_position == destination){
            print_path(current_label);
            return;
        }

        vector<Extension> extensions = get_extensions(*current_label, graph);
        for(auto const&ext : extensions){
            shared_ptr<Label> lambda_prime = ref(current_label, ext, graph);
            
            if (h_cache[lambda_prime->convoy_position] < 0) {
                h_cache[lambda_prime->convoy_position] = calculate_heuristic(graph, lambda_prime->convoy_position, destination);
            }
            lambda_prime->h = h_cache[lambda_prime->convoy_position];
            lambda_prime->f = lambda_prime->total_cost + lambda_prime->h; 
            
            if(lambda_prime->f > UB) continue;

            if (is_non_dominated(lambda_prime, D)) {
                L_open.push(lambda_prime);
                D[{lambda_prime->convoy_position, lambda_prime->service_position, lambda_prime->delta, lambda_prime->SV_term}].push_back(lambda_prime);
                
                if (lambda_prime->convoy_position == destination && lambda_prime->total_cost < UB) {
                    UB = lambda_prime->total_cost;
                }
            }
        }
    }
    cout<< "No feasible path found." << endl;
}

int main() {
    Graph g(25);
    auto get_node = [](int x, int y) { return y * 5 + x; };

    set<pair<int, int>> impeded_edges = {
        {get_node(0,2), get_node(1,2)}, {get_node(2,2), get_node(3,2)}, {get_node(3,2), get_node(4,2)},
        {get_node(1,3), get_node(2,3)}, {get_node(2,3), get_node(3,3)}, {get_node(2,4), get_node(3,4)},
        {get_node(1,1), get_node(1,2)}, {get_node(1,2), get_node(1,3)}, {get_node(1,3), get_node(1,4)},
        {get_node(2,1), get_node(2,2)}, {get_node(3,1), get_node(3,2)}, {get_node(3,2), get_node(3,3)},
        {get_node(3,3), get_node(3,4)}, {get_node(4,0), get_node(4,1)}, {get_node(4,1), get_node(4,2)},
        {get_node(4,2), get_node(4,3)}, {get_node(4,3), get_node(4,4)}
    };

    double drive_convoy = 10.0, drive_jcb = 20.0, repair_time = 30.0, penalty = 500.0;

    for (int y = 0; y < 5; y++) {
        for (int x = 0; x < 5; x++) {
            int current_node = get_node(x, y);
            if (x < 4) {
                int right = get_node(x + 1, y);
                bool is_red = impeded_edges.count({current_node, right}) || impeded_edges.count({right, current_node});
                g.addEdge(current_node, right, drive_convoy, penalty, drive_jcb, repair_time, is_red);
            }
            if (y < 4) {
                int top = get_node(x, y + 1);
                bool is_red = impeded_edges.count({current_node, top}) || impeded_edges.count({top, current_node});
                g.addEdge(current_node, top, drive_convoy, penalty, drive_jcb, repair_time, is_red);
            }
        }
    }

    int convoy_start = get_node(0, 0); 
    int jcb_start = get_node(4, 0);    
    int destination = get_node(4, 4);  

    cout << "=== INITIALIZING GPLA*  ===" << endl;
    gpla_star(g, convoy_start, jcb_start, destination);

    return 0;
}
