 #include <bits/stdc++.h>
using namespace std;
const double BAT_CAP = 500.0;
const double EPS = 1e-7;
const double WAIT_EPS = 1e-3;
struct JVal {
int type = 0;
double num = 0.0;
string str;
vector<JVal> arr;
map<string, JVal> obj;
const JVal &operator[](const string &k) const {
static JVal emp;
auto it = obj.find(k);
return it == obj.end() ? emp : it->second;
}
const JVal &operator[](int i) const {
static JVal emp;
return (i >= 0 && i < (int)arr.size()) ? arr[i] : emp;
}
const JVal &get(const string &k) const { return (*this)[k]; }
double asDouble(double def = 0.0) const { return type == 1 ? num : def; }
string asString(const string &def = "") const { return type == 2 ? str : def; }
};
struct Parser {
string s;
size_t i = 0;
explicit Parser(string in) : s(std::move(in)) {}
void skip() {
while (i < s.size() && isspace((unsigned char)s[i])) ++i;
}
JVal parse() {
skip();
return parseValue();
}
JVal parseValue() {
skip();
if (i >= s.size()) return {};
if (s[i] == '"') return parseString();
if (s[i] == '[') return parseArray();
if (s[i] == '{') return parseObject();
if (s.compare(i, 4, "null") == 0) {
i += 4;
return {};
}
if (s.compare(i, 4, "true") == 0) {
i += 4;
JVal v; v.type = 1; v.num = 1.0;
return v;
}
if (s.compare(i, 5, "false") == 0) {
i += 5;
JVal v; v.type = 1; v.num = 0.0;
return v;
}
return parseNumber();
}
JVal parseString() {
JVal v;
v.type = 2;
++i;
while (i < s.size() && s[i] != '"') {
if (s[i] == '\\' && i + 1 < s.size()) {
char c = s[++i];
if (c == 'n') v.str.push_back('\n');
else if (c == 't') v.str.push_back('\t');
else if (c == 'r') v.str.push_back('\r');
else v.str.push_back(c);
++i;
} else {
v.str.push_back(s[i++]);
}
}
if (i < s.size() && s[i] == '"') ++i;
return v;
}
JVal parseNumber() {
JVal v;
v.type = 1;
size_t st = i;
if (i < s.size() && s[i] == '-') ++i;
while (i < s.size() && isdigit((unsigned char)s[i])) ++i;
if (i < s.size() && s[i] == '.') {
++i;
while (i < s.size() && isdigit((unsigned char)s[i])) ++i;
}
if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
++i;
if (i < s.size() && (s[i] == '+' || s[i] == '-')) ++i;
while (i < s.size() && isdigit((unsigned char)s[i])) ++i;
}
v.num = strtod(s.c_str() + st, nullptr);
return v;
}
JVal parseArray() {
JVal v;
v.type = 3;
++i;
skip();
if (i < s.size() && s[i] == ']') {
++i;
return v;
}
while (i < s.size()) {
v.arr.push_back(parseValue());
skip();
if (i < s.size() && s[i] == ',') {
++i;
continue;
}
if (i < s.size() && s[i] == ']') ++i;
break;
}
return v;
}
JVal parseObject() {
JVal v;
v.type = 4;
++i;
skip();
if (i < s.size() && s[i] == '}') {
++i;
return v;
}
while (i < s.size()) {
skip();
JVal key = parseString();
skip();
if (i < s.size() && s[i] == ':') ++i;
v.obj[key.str] = parseValue();
skip();
if (i < s.size() && s[i] == ',') {
++i;
continue;
}
if (i < s.size() && s[i] == '}') ++i;
break;
}
return v;
}
};
struct Point {
double x = 0.0, y = 0.0;
};
struct Zone {
string shape;
Point center;
double radius = 0.0, x1 = 0.0, y1 = 0.0, x2 = 0.0, y2 = 0.0;
double tStart = 0.0, tEnd = numeric_limits<double>::infinity();
};
struct Delivery {
string id;
Point p;
double weight = 0.0, deadline = 0.0;
};
struct Step {
Point p;
double t = 0.0;
string action, deliveryId;
vector<string> deliveryIds;
};
struct DroneState {
int idx = 0;
string id;
double cap = 0.0, t = 0.0;
vector<Step> path;
bool closed = false;
};
struct CachedPath {
bool ok = false;
vector<Point> pts;
double len = 0.0;
double duration = 0.0;
double wait = 0.0;
};
struct Leg {
string action;
int deliveryIndex = -1;
CachedPath path;
};
struct Trip {
vector<Leg> legs;
double distance = 0.0;
double duration = 0.0;
double energy = 0.0;
double charge = 0.0, charge2 = 0.0;
};
double distPt(const Point &a, const Point &b) {
return hypot(a.x - b.x, a.y - b.y);
}
double cleanNum(double x) {
if (fabs(x) < 1e-9) x = 0.0;
return round(x * 1000000.0) / 1000000.0;
}
string pointKey(const Point &p) {
return to_string(llround(p.x * 10000000.0)) + "," + to_string(llround(p.y * 10000000.0));
}
double pathLength(const vector<Point> &pts) {
double ans = 0.0;
for (size_t i = 1; i < pts.size(); ++i) ans += distPt(pts[i - 1], pts[i]);
return ans;
}
bool samePoint(const Point &a, const Point &b) {
return fabs(a.x - b.x) <= 1e-8 && fabs(a.y - b.y) <= 1e-8;
}
bool pointInZone(const Point &p, const Zone &z, double pad = 0.0) {
if (z.shape == "circle")
return distPt(p, z.center) <= z.radius + pad + EPS;
double xmin = min(z.x1, z.x2) - pad, xmax = max(z.x1, z.x2) + pad;
double ymin = min(z.y1, z.y2) - pad, ymax = max(z.y1, z.y2) + pad;
return xmin - EPS <= p.x && p.x <= xmax + EPS && ymin - EPS <= p.y && p.y <= ymax + EPS;
}
bool segmentCircleBlocked(const Point &a, const Point &b, const Zone &z, double pad = 0.0) {
double vx = b.x - a.x, vy = b.y - a.y, len2 = vx * vx + vy * vy;
if (len2 <= EPS) return pointInZone(a, z, pad);
double u = ((z.center.x - a.x) * vx + (z.center.y - a.y) * vy) / len2;
u = max(0.0, min(1.0, u));
return distPt({a.x + vx * u, a.y + vy * u}, z.center) <= z.radius + pad + EPS;
}
bool segmentRectBlocked(const Point &a, const Point &b, const Zone &z, double pad = 0.0) {
double xmin = min(z.x1, z.x2) - pad, xmax = max(z.x1, z.x2) + pad;
double ymin = min(z.y1, z.y2) - pad, ymax = max(z.y1, z.y2) + pad;
if (xmin - EPS <= a.x && a.x <= xmax + EPS && ymin - EPS <= a.y && a.y <= ymax + EPS) return true;
if (xmin - EPS <= b.x && b.x <= xmax + EPS && ymin - EPS <= b.y && b.y <= ymax + EPS) return true;
double dx = b.x - a.x, dy = b.y - a.y, t0 = 0.0, t1 = 1.0;
pair<double, double> chk[4] = {{-dx, a.x - xmin}, {dx, xmax - a.x}, {-dy, a.y - ymin}, {dy, ymax - a.y}};
for (auto [p, q] : chk) {
if (fabs(p) <= EPS) {
if (q < -EPS) return false;
continue;
}
double r = q / p;
if (p < 0) {
if (r > t1 + EPS) return false;
t0 = max(t0, r);
} else {
if (r < t0 - EPS) return false;
t1 = min(t1, r);
}
}
return t0 <= t1 + EPS;
}
bool insideAny(const Point &p, const vector<Zone> &zones, double pad = 0.0) {
for (const Zone &z : zones)
if (pointInZone(p, z, pad)) return true;
return false;
}
bool blockedSegment(const Point &a, const Point &b, const vector<Zone> &zones, double pad = 0.0) {
for (const Zone &z : zones) {
if (z.shape == "circle") {
if (segmentCircleBlocked(a, b, z, pad)) return true;
} else if (segmentRectBlocked(a, b, z, pad)) {
return true;
}
}
return false;
}
bool timeWindowOverlaps(double enterU, double exitU, double len, double depart, const Zone &z) {
double enterT = depart + max(0.0, enterU) * len;
double exitT = depart + min(1.0, exitU) * len;
return max(enterT, z.tStart) <= min(exitT, z.tEnd) + EPS;
}
bool segmentCircleBlockedTimed(const Point &a, const Point &b, const Zone &z, double depart, double pad = 0.0) {
double vx = b.x - a.x, vy = b.y - a.y;
double len = hypot(vx, vy);
if (len <= EPS)
return pointInZone(a, z, pad) && depart + EPS >= z.tStart && depart <= z.tEnd + EPS;
double fx = a.x - z.center.x, fy = a.y - z.center.y;
double r = z.radius + pad;
double qa = vx * vx + vy * vy;
double qb = 2.0 * (fx * vx + fy * vy);
double qc = fx * fx + fy * fy - r * r;
double disc = qb * qb - 4.0 * qa * qc;
if (qc <= EPS) {
double exitU = 1.0;
if (disc >= -EPS) {
disc = max(0.0, disc);
double u1 = (-qb - sqrt(disc)) / (2.0 * qa);
double u2 = (-qb + sqrt(disc)) / (2.0 * qa);
exitU = max(u1, u2);
}
return timeWindowOverlaps(0.0, exitU, len, depart, z);
}
if (disc < -EPS) return false;
disc = max(0.0, disc);
double u1 = (-qb - sqrt(disc)) / (2.0 * qa);
double u2 = (-qb + sqrt(disc)) / (2.0 * qa);
if (u2 < -EPS || u1 > 1.0 + EPS) return false;
return timeWindowOverlaps(u1, u2, len, depart, z);
}
bool segmentRectBlockedTimed(const Point &a, const Point &b, const Zone &z, double depart, double pad = 0.0) {
double xmin = min(z.x1, z.x2) - pad, xmax = max(z.x1, z.x2) + pad;
double ymin = min(z.y1, z.y2) - pad, ymax = max(z.y1, z.y2) + pad;
double dx = b.x - a.x, dy = b.y - a.y;
double len = hypot(dx, dy);
if (len <= EPS)
return pointInZone(a, z, pad) && depart + EPS >= z.tStart && depart <= z.tEnd + EPS;
double t0 = 0.0, t1 = 1.0;
pair<double, double> chk[4] = {{-dx, a.x - xmin}, {dx, xmax - a.x}, {-dy, a.y - ymin}, {dy, ymax - a.y}};
for (auto [p, q] : chk) {
if (fabs(p) <= EPS) {
if (q < -EPS) return false;
continue;
}
double r = q / p;
if (p < 0) {
if (r > t1 + EPS) return false;
t0 = max(t0, r);
} else {
if (r < t0 - EPS) return false;
t1 = min(t1, r);
}
}
return timeWindowOverlaps(t0, t1, len, depart, z);
}
bool blockedSegmentTimed(const Point &a, const Point &b, const vector<Zone> &zones, double depart, double pad = 0.0) {
for (const Zone &z : zones) {
if (z.shape == "circle") {
if (segmentCircleBlockedTimed(a, b, z, depart, pad)) return true;
} else if (segmentRectBlockedTimed(a, b, z, depart, pad)) {
return true;
}
}
return false;
}
bool segmentZoneInterval(const Point &a, const Point &b, const Zone &z, double pad, double &enter, double &exit) {
double dx = b.x - a.x, dy = b.y - a.y;
double len = hypot(dx, dy);
enter = exit = 0.0;
if (len <= EPS) {
if (pointInZone(a, z, pad)) {
enter = exit = 0.0;
return true;
}
return false;
}
if (z.shape == "circle") {
double fx = a.x - z.center.x, fy = a.y - z.center.y;
double r = z.radius + pad;
double A = dx * dx + dy * dy;
double B = 2.0 * (fx * dx + fy * dy);
double C = fx * fx + fy * fy - r * r;
double disc = B * B - 4.0 * A * C;
if (C <= EPS) {
enter = 0.0;
if (disc < -EPS) {
exit = 1.0;
return true;
}
disc = max(0.0, disc);
double u1 = (-B - sqrt(disc)) / (2.0 * A);
double u2 = (-B + sqrt(disc)) / (2.0 * A);
exit = min(1.0, max(u1, u2));
if (exit < -EPS) return false;
exit = max(0.0, exit);
return true;
}
if (disc < -EPS) return false;
disc = max(0.0, disc);
double u1 = (-B - sqrt(disc)) / (2.0 * A);
double u2 = (-B + sqrt(disc)) / (2.0 * A);
if (u2 < -EPS || u1 > 1.0 + EPS) return false;
enter = max(0.0, u1);
exit = min(1.0, u2);
return enter <= exit + EPS;
}
double xmin = min(z.x1, z.x2) - pad, xmax = max(z.x1, z.x2) + pad;
double ymin = min(z.y1, z.y2) - pad, ymax = max(z.y1, z.y2) + pad;
double t0 = 0.0, t1 = 1.0;
pair<double, double> chk[4] = {{-dx, a.x - xmin}, {dx, xmax - a.x}, {-dy, a.y - ymin}, {dy, ymax - a.y}};
for (auto [p, q] : chk) {
if (fabs(p) <= EPS) {
if (q < -EPS) return false;
continue;
}
double r = q / p;
if (p < 0) {
if (r > t1 + EPS) return false;
t0 = max(t0, r);
} else {
if (r < t0 - EPS) return false;
t1 = min(t1, r);
}
}
enter = t0;
exit = t1;
return enter <= exit + EPS;
}
CachedPath waitDirectPath(const Point &a, const Point &b, const vector<Zone> &zones, double depart) {
double len = distPt(a, b);
if (len <= EPS) return {true, {a, b}, 0.0, 0.0, 0.0};
const double MAX_EXTRA_WAIT = 1000000.0;
double dep = depart;
for (int iter = 0; iter < (int)zones.size() + 8; ++iter) {
bool changed = false;
double bestDep = dep;
for (const Zone &z : zones) {
double u0, u1;
if (!segmentZoneInterval(a, b, z, 1e-5, u0, u1)) continue;
double enterT = dep + max(0.0, u0) * len;
double exitT = dep + min(1.0, u1) * len;
bool overlap = max(enterT, z.tStart) <= min(exitT, z.tEnd) + EPS;
if (overlap) {
if (!isfinite(z.tEnd)) return {};
bestDep = max(bestDep, z.tEnd - max(0.0, u0) * len + WAIT_EPS);
changed = true;
}
}
if (!changed) {
double w = max(0.0, dep - depart);
return {true, {a, b}, len, len + w, w};
}
if (bestDep <= dep + EPS) bestDep = dep + WAIT_EPS;
dep = bestDep;
if (dep - depart > MAX_EXTRA_WAIT) return {};
}
return {};
}
Point clampToMap(Point p, double w, double h) {
p.x = min(max(p.x, 0.0), w);
p.y = min(max(p.y, 0.0), h);
return p;
}
vector<Point> buildWaypoints(double w, double h, const vector<Zone> &zones) {
vector<Point> raw, ans;
unordered_map<string, int> seen;
double margin = max(max(w, h), 100.0) * 0.01 + 1.0;
for (const Zone &z : zones) {
if (z.shape == "circle") {
double r = z.radius + margin;
for (int i = 0; i < 24; ++i) {
double ang = 2.0 * acos(-1.0) * i / 24.0;
raw.push_back({z.center.x + r * cos(ang), z.center.y + r * sin(ang)});
}
} else {
double xmin = min(z.x1, z.x2), xmax = max(z.x1, z.x2);
double ymin = min(z.y1, z.y2), ymax = max(z.y1, z.y2);
raw.push_back({xmin - margin, ymin - margin});
raw.push_back({xmin - margin, ymax + margin});
raw.push_back({xmax + margin, ymin - margin});
raw.push_back({xmax + margin, ymax + margin});
raw.push_back({(xmin + xmax) / 2.0, ymin - margin});
raw.push_back({(xmin + xmax) / 2.0, ymax + margin});
raw.push_back({xmin - margin, (ymin + ymax) / 2.0});
raw.push_back({xmax + margin, (ymin + ymax) / 2.0});
}
}
for (Point p : raw) {
Point q = clampToMap(p, w, h);
string key = pointKey(q);
if (!seen.count(key) && !insideAny(q, zones, 1e-5)) {
seen[key] = 1;
ans.push_back(q);
}
}
return ans;
}
vector<vector<pair<int, double>>> buildWaypointGraph(const vector<Point> &wp, const vector<Zone> &zones) {
vector<vector<pair<int, double>>> g(wp.size());
for (int i = 0; i < (int)wp.size(); ++i) {
for (int j = i + 1; j < (int)wp.size(); ++j) {
if (!blockedSegment(wp[i], wp[j], zones, 1e-5)) {
double d = distPt(wp[i], wp[j]);
g[i].push_back({j, d});
g[j].push_back({i, d});
}
}
}
return g;
}
CachedPath directPath(const Point &a, const Point &b, const vector<Zone> &zones) {
if (samePoint(a, b)) return {true, {a, b}, 0.0, 0.0, 0.0};
if (insideAny(a, zones, 1e-5) || insideAny(b, zones, 1e-5) || blockedSegment(a, b, zones, 1e-5))
return {};
double len = distPt(a, b);
return {true, {a, b}, len, len, 0.0};
}
CachedPath timedDirectPath(const Point &a, const Point &b, const vector<Zone> &zones, double depart) {
if (samePoint(a, b)) return {true, {a, b}, 0.0, 0.0, 0.0};
if (blockedSegmentTimed(a, b, zones, depart, 1e-5)) return {};
double len = distPt(a, b);
return {true, {a, b}, len, len, 0.0};
}
CachedPath shortestSafePath(const Point &st, const Point &gl, const vector<Point> &wp,
const vector<vector<pair<int, double>>> &wpGraph, const vector<Zone> &zones) {
CachedPath straight = directPath(st, gl, zones);
if (straight.ok) return straight;
if (insideAny(st, zones, 1e-5) || insideAny(gl, zones, 1e-5)) return {};
int n = (int)wp.size() + 2;
vector<pair<int, double>> stEdges;
vector<double> glW(n, -1.0);
for (int i = 0; i < (int)wp.size(); ++i) {
int node = i + 2;
if (!blockedSegment(st, wp[i], zones, 1e-5))
stEdges.push_back({node, distPt(st, wp[i])});
if (!blockedSegment(wp[i], gl, zones, 1e-5))
glW[node] = distPt(wp[i], gl);
}
if (stEdges.empty()) return {};
vector<double> best(n, numeric_limits<double>::infinity());
vector<int> par(n, -1);
priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
best[0] = 0.0;
pq.push({0.0, 0});
while (!pq.empty()) {
auto [cur, u] = pq.top();
pq.pop();
if (cur > best[u] + EPS) continue;
if (u == 1) break;
if (u == 0) {
for (auto [v, w] : stEdges) {
if (cur + w + EPS < best[v]) {
best[v] = cur + w;
par[v] = u;
pq.push({best[v], v});
}
}
} else {
if (glW[u] >= 0.0 && cur + glW[u] + EPS < best[1]) {
best[1] = cur + glW[u];
par[1] = u;
pq.push({best[1], 1});
}
if (u >= 2) {
for (auto [v0, w] : wpGraph[u - 2]) {
int v = v0 + 2;
if (cur + w + EPS < best[v]) {
best[v] = cur + w;
par[v] = u;
pq.push({best[v], v});
}
}
}
}
}
if (!isfinite(best[1])) return {};
vector<Point> pts;
for (int node = 1; node != -1; node = par[node]) {
if (node == 0) pts.push_back(st);
else if (node == 1) pts.push_back(gl);
else pts.push_back(wp[node - 2]);
}
reverse(pts.begin(), pts.end());
double len = pathLength(pts);
return {true, pts, len, len, 0.0};
}
double localTripPenalty(const Trip &t) {
return 0.10 * t.energy + 0.05 * t.duration;
}
bool makeTrip(const Point &wh, const vector<int> &ord, const vector<Delivery> &d, double startT,
const function<CachedPath(Point, Point, double)> &getPath, Trip &out) {
out = Trip();
double rem = 0.0;
for (int id : ord) rem += d[id].weight;
Point cur = wh;
double depart = startT;
for (int id : ord) {
CachedPath route = getPath(cur, d[id].p, depart);
if (!route.ok) return false;
out.energy += route.len * (1.0 + rem);
out.distance += route.len;
out.duration += route.duration;
out.legs.push_back({"DELIVER", id, route});
depart += route.duration;
rem -= d[id].weight;
cur = d[id].p;
}
CachedPath back = getPath(cur, wh, depart);
if (!back.ok) return false;
out.energy += back.len;
out.distance += back.len;
out.duration += back.duration;
out.legs.push_back({"RETURN", -1, back});
return out.energy <= BAT_CAP + 1e-6;
}
bool makeFinalStationTrip(
const Point &wh, const vector<int> &ord, const vector<Point> &stations, const vector<Delivery> &d,
double startT, const function<CachedPath(Point, Point, double)> &getPath, Trip &out) {
out = Trip();
if (ord.empty() || stations.empty()) return false;
double rem = 0.0;
for (int id : ord) rem += d[id].weight;
Point cur = wh;
double depart = startT;
for (int id : ord) {
CachedPath route = getPath(cur, d[id].p, depart);
if (!route.ok) return false;
out.energy += route.len * (1.0 + rem);
out.distance += route.len;
out.duration += route.duration;
out.legs.push_back({"DELIVER", id, route});
depart += route.duration;
rem -= d[id].weight;
cur = d[id].p;
}
bool found = false;
CachedPath bestBack;
double bestVal = numeric_limits<double>::infinity();
for (const Point &station : stations) {
CachedPath route = getPath(cur, station, depart);
if (!route.ok) continue;
double val = 0.10 * route.len + 0.05 * route.duration;
if (!found || val < bestVal) {
found = true;
bestVal = val;
bestBack = route;
}
}
if (!found) return false;
out.energy += bestBack.len;
out.distance += bestBack.len;
out.duration += bestBack.duration;
out.legs.push_back({"RETURN", -1, bestBack});
return out.energy <= BAT_CAP + 1e-6;
}
bool makeRechargeTrip(const Point &wh,const vector<int> &ord,const vector<Point> &stations,const vector<Delivery> &d,double startT,const function<CachedPath(Point,Point,double)> &getPath,Trip &out){
out=Trip();if(ord.empty()||stations.empty())return false;double rem=0;for(int id:ord)rem+=d[id].weight;Point cur=wh;double depart=startT;
for(int id:ord){CachedPath r=getPath(cur,d[id].p,depart);if(!r.ok)return false;out.energy+=r.len*(1.0+rem);out.distance+=r.len;out.duration+=r.duration;out.legs.push_back({"DELIVER",id,r});depart+=r.duration;rem-=d[id].weight;cur=d[id].p;}
bool found=false;Trip best;double bestVal=1e100;
for(const Point&st:stations){CachedPath toS=getPath(cur,st,depart);if(!toS.ok)continue;double e0=out.energy+toS.len;if(e0>BAT_CAP+1e-6)continue;double arr=depart+toS.duration;double bat=BAT_CAP-e0,chg=0;CachedPath home;bool ok=false;for(int it=0;it<3;++it){home=getPath(st,wh,arr+chg);if(!home.ok){ok=false;break;}double need=max(0.0,(home.len-bat)/2.0);if(fabs(need-chg)<1e-6){ok=true;break;}chg=need;}if(!ok||bat+2*chg+1e-6<home.len)continue;Trip cand=out;cand.energy=e0+home.len;cand.distance=out.distance+toS.len+home.len;cand.duration=out.duration+toS.duration+chg+home.duration;cand.charge=chg;cand.legs.push_back({"CHARGE",-1,toS});cand.legs.push_back({"RETURN",-1,home});double val=0.10*cand.energy+0.05*cand.duration;if(val<bestVal){bestVal=val;best=cand;found=true;}}
if(!found)return false;out=best;return true;}
bool makePrechargeOne(const Point&wh,int id,const vector<Point>&stn,const vector<Delivery>&d,double stt,const function<CachedPath(Point,Point,double)>&gp,bool home,Trip&out){out=Trip();if(stn.empty())return false;double w=d[id].weight,bv=1e100;bool fd=false;Trip best;for(const Point&s:stn){CachedPath a=gp(wh,s,stt);if(!a.ok)continue;double e1=a.len*(1+w);if(e1>BAT_CAP+EPS)continue;double t1=stt+a.duration;for(int k=0;k<(home?(int)stn.size():((int)stn.size()+1));++k){Point ed=home?stn[k]:(k?stn[k-1]:wh);double ch=0;CachedPath b,c;bool ok=false;for(int it=0;it<3;++it){b=gp(s,d[id].p,t1+ch);if(!b.ok)break;double td=t1+ch+b.duration;c=gp(d[id].p,ed,td);if(!c.ok)break;double need=max(0.0,(b.len*(1+w)+c.len-(BAT_CAP-e1))/2.0);if(fabs(need-ch)<1e-6){ok=true;break;}ch=need;}if(!ok||ch>e1/2+EPS)continue;double e2=b.len*(1+w),td=t1+ch+b.duration;if(td>d[id].deadline+1e-6||e2+c.len>BAT_CAP+EPS)continue;Trip q;q.energy=e1+e2+c.len;q.distance=a.len+b.len+c.len;q.duration=a.duration+ch+b.duration+c.duration;q.charge=ch;q.legs.push_back({"CHARGE",-1,a});q.legs.push_back({"DELIVER",id,b});if(home){double ch2=0;CachedPath h;double bat=BAT_CAP-e2-c.len;bool ok2=false,t2=td+c.duration;for(int it=0;it<3;++it){h=gp(ed,wh,t2+ch2);if(!h.ok)break;double need=max(0.0,(h.len-bat)/2.0);if(fabs(need-ch2)<1e-6){ok2=true;break;}ch2=need;}if(!ok2||ch2>(BAT_CAP-bat)/2+EPS)continue;q.energy+=h.len;q.distance+=h.len;q.duration+=ch2+h.duration;q.charge2=ch2;q.legs.push_back({"CHARGE",-1,c});q.legs.push_back({"RETURN",-1,h});}else q.legs.push_back({"RETURN",-1,c});double val=localTripPenalty(q);if(val<bv){bv=val;best=q;fd=true;}}}if(!fd)return false;out=best;return true;}
bool tripOnTime(const DroneState &st, const Trip &trip, const vector<Delivery> &d) {
double t = st.t;
for (const Leg &lg : trip.legs) {
t += lg.path.duration;
if (lg.action == "DELIVER" && t > d[lg.deliveryIndex].deadline + 1e-6)
return false;
}
return true;
}
Step makeStep(Point p, double t, const string &action) {
Step s;
s.p = {cleanNum(p.x), cleanNum(p.y)};
s.t = cleanNum(t);
s.action = action;
return s;
}
double appendMove(vector<Step> &out, const CachedPath &route, double curT, const string &action, const string &deliveryId = "") {
if (out.empty()) return curT;
if (route.wait > 1e-6) {
curT += route.wait;
out.push_back(makeStep(out.back().p, curT, "WAIT"));
}
for (int i = 1; i + 1 < (int)route.pts.size(); ++i) {
curT += distPt(out.back().p, route.pts[i]);
out.push_back(makeStep(route.pts[i], curT, "WAYPOINT"));
}
curT += distPt(out.back().p, route.pts.back());
Step s = makeStep(route.pts.back(), curT, action);
s.deliveryId = deliveryId;
out.push_back(s);
return curT;
}
string esc(const string &s) {
string out;
for (char c : s) {
if (c == '"' || c == '\\') {
out.push_back('\\');
out.push_back(c);
} else if (c == '\n') {
out += "\\n";
} else {
out.push_back(c);
}
}
return out;
}
void writeNum(ostream &os, double x) {
os << fixed << setprecision(6) << cleanNum(x);
}
void writeStep(ostream &os, const Step &s) {
os << "{\"x\":";
writeNum(os, s.p.x);
os << ",\"y\":";
writeNum(os, s.p.y);
os << ",\"t\":";
writeNum(os, s.t);
os << ",\"action\":\"" << esc(s.action) << "\"";
if (!s.deliveryId.empty())
os << ",\"delivery_id\":\"" << esc(s.deliveryId) << "\"";
if (!s.deliveryIds.empty()) {
os << ",\"delivery_ids\":[";
for (int i = 0; i < (int)s.deliveryIds.size(); ++i) {
if (i) os << ',';
os << "\"" << esc(s.deliveryIds[i]) << "\"";
}
os << "]";
}
os << "}";
}
bool buildDirectTripNoZones(const Point &wh, const vector<int> &ord, const vector<Delivery> &d,
double startT, Trip &out) {
out = Trip();
if (ord.empty()) return false;
double rem = 0.0;
for (int id : ord) rem += d[id].weight;
Point cur = wh;
double t = startT;
for (int id : ord) {
Point nxt = d[id].p;
double len = distPt(cur, nxt);
CachedPath route{true, {cur, nxt}, len, len, 0.0};
out.energy += len * (1.0 + rem);
out.distance += len;
out.duration += len;
t += len;
if (t > d[id].deadline + 1e-6) return false;
out.legs.push_back({"DELIVER", id, route});
rem -= d[id].weight;
cur = nxt;
}
double backLen = distPt(cur, wh);
CachedPath back{true, {cur, wh}, backLen, backLen, 0.0};
out.energy += backLen;
out.distance += backLen;
out.duration += backLen;
out.legs.push_back({"RETURN", -1, back});
return out.energy <= BAT_CAP + 1e-6;
}
bool bestDirectTripNoZones(const Point &wh, vector<int> ids, const vector<Delivery> &d,
double startT, Trip &bestTrip) {
if (ids.empty()) return false;
sort(ids.begin(), ids.end());
bool ok = false;
double bestVal = numeric_limits<double>::infinity();
if ((int)ids.size() <= 7) {
do {
Trip cur;
if (!buildDirectTripNoZones(wh, ids, d, startT, cur)) continue;
double val = 0.10 * cur.energy + 0.05 * cur.duration;
if (!ok || val < bestVal - 1e-9 ||
(fabs(val - bestVal) <= 1e-9 && cur.duration < bestTrip.duration)) {
ok = true;
bestVal = val;
bestTrip = cur;
}
} while (next_permutation(ids.begin(), ids.end()));
return ok;
}
vector<int> rem = ids, ord;
Point cur = wh;
while (!rem.empty()) {
int bi = 0;
double bd = distPt(cur, d[rem[0]].p);
for (int i = 1; i < (int)rem.size(); ++i) {
double dd = distPt(cur, d[rem[i]].p);
if (dd < bd) {
bd = dd;
bi = i;
}
}
ord.push_back(rem[bi]);
cur = d[rem[bi]].p;
rem.erase(rem.begin() + bi);
}
Trip base;
if (!buildDirectTripNoZones(wh, ord, d, startT, base)) return false;
bool improved = true;
while (improved) {
improved = false;
for (int i = 0; i + 1 < (int)ord.size(); ++i) {
for (int j = i + 1; j < (int)ord.size(); ++j) {
vector<int> trial = ord;
reverse(trial.begin() + i, trial.begin() + j + 1);
Trip tr;
if (!buildDirectTripNoZones(wh, trial, d, startT, tr)) continue;
double oldVal = 0.10 * base.energy + 0.05 * base.duration;
double newVal = 0.10 * tr.energy + 0.05 * tr.duration;
if (newVal + 1e-9 < oldVal) {
ord.swap(trial);
base = tr;
improved = true;
}
}
}
}
bestTrip = base;
return true;
}
bool runLargeNoZoneSweepOptimizer(const Point &wh, const vector<Delivery> &dlv,
vector<DroneState> &drones) {
if (drones.empty() || dlv.size() < 200) return false;
double cap = drones[0].cap;
for (const DroneState &dr : drones) {
if (fabs(dr.cap - cap) > 1e-9) return false;
}
double minDeadline = numeric_limits<double>::infinity();
for (const Delivery &x : dlv) minDeadline = min(minDeadline, x.deadline);
if (minDeadline < 100000.0) return false;
struct Item { double ang, rad; int id; };
vector<Item> items;
items.reserve(dlv.size());
for (int i = 0; i < (int)dlv.size(); ++i) {
if (dlv[i].weight > cap + 1e-9) continue;
Trip tr;
if (!bestDirectTripNoZones(wh, vector<int>{i}, dlv, 0.0, tr)) continue;
double ang = atan2(dlv[i].p.y - wh.y, dlv[i].p.x - wh.x);
double rad = distPt(wh, dlv[i].p);
items.push_back({ang, rad, i});
}
if ((int)items.size() <= 1500) return false;
sort(items.begin(), items.end(), [](const Item &a, const Item &b) {
if (fabs(a.ang - b.ang) > 1e-12) return a.ang < b.ang;
return a.rad < b.rad;
});
int n = (int)items.size();
vector<int> ids(n);
for (int i = 0; i < n; ++i) ids[i] = items[i].id;
const int MAX_GROUP = 6;
vector<char> used(dlv.size(), 0);
vector<vector<int>> groupIds;
vector<Trip> groupTrips;
groupIds.reserve((n + 3) / 4);
groupTrips.reserve((n + 3) / 4);
for (int i = 0; i < n; ++i) {
int seed = ids[i];
if (used[seed]) continue;
vector<int> group{seed};
used[seed] = 1;
double totalW = dlv[seed].weight;
int scanned = 0;
for (int off = 1; off < n && (int)group.size() < MAX_GROUP && scanned < 80; ++off) {
int cand = ids[(i + off) % n];
if (used[cand]) continue;
++scanned;
if (totalW + dlv[cand].weight > cap + 1e-9) continue;
vector<int> trial = group;
trial.push_back(cand);
Trip tr;
if (bestDirectTripNoZones(wh, trial, dlv, 0.0, tr)) {
group.swap(trial);
used[cand] = 1;
totalW += dlv[cand].weight;
}
}
Trip finalTrip;
if (bestDirectTripNoZones(wh, group, dlv, 0.0, finalTrip)) {
groupIds.push_back(group);
groupTrips.push_back(finalTrip);
}
}
vector<int> ord(groupTrips.size());
iota(ord.begin(), ord.end(), 0);
sort(ord.begin(), ord.end(), [&](int a, int b) {
if (fabs(groupTrips[a].duration - groupTrips[b].duration) > 1e-9)
return groupTrips[a].duration > groupTrips[b].duration;
return groupTrips[a].energy > groupTrips[b].energy;
});
priority_queue<pair<double,int>, vector<pair<double,int>>, greater<pair<double,int>>> avail;
for (int i = 0; i < (int)drones.size(); ++i) {
drones[i].path.clear();
drones[i].t = 0.0;
drones[i].closed = false;
avail.push({0.0, i});
}
for (int gi : ord) {
auto [tm, di] = avail.top();
avail.pop();
DroneState &st = drones[di];
Step pickup = makeStep(wh, st.t, "PICKUP");
for (int id : groupIds[gi]) pickup.deliveryIds.push_back(dlv[id].id);
st.path.push_back(pickup);
double curT = st.t;
for (const Leg &lg : groupTrips[gi].legs) {
if (lg.action == "DELIVER") curT = appendMove(st.path, lg.path, curT, "DELIVER", dlv[lg.deliveryIndex].id);
else curT = appendMove(st.path, lg.path, curT, "RETURN");
}
st.t = curT;
avail.push({st.t, di});
}
return true;
}
bool runLargeNoZoneClarkeOptimizer(const Point &wh, const vector<Delivery> &dlv,
vector<DroneState> &drones) {
if (drones.empty() || dlv.size() < 200) return false;
double cap = drones[0].cap;
for (const DroneState &dr : drones) {
if (fabs(dr.cap - cap) > 1e-9) return false;
}
double minDeadline = numeric_limits<double>::infinity();
for (const Delivery &x : dlv) minDeadline = min(minDeadline, x.deadline);
if (minDeadline < 100000.0) return false;
struct Item { double ang, rad; int id; };
vector<Item> items;
items.reserve(dlv.size());
vector<Trip> singleTrip(dlv.size());
vector<double> singlePenalty(dlv.size(), 0.0);
for (int i = 0; i < (int)dlv.size(); ++i) {
if (dlv[i].weight > cap + 1e-9) continue;
Trip tr;
if (!bestDirectTripNoZones(wh, vector<int>{i}, dlv, 0.0, tr)) continue;
singleTrip[i] = tr;
singlePenalty[i] = 0.10 * tr.energy + 0.05 * tr.duration;
double ang = atan2(dlv[i].p.y - wh.y, dlv[i].p.x - wh.x);
double rad = distPt(wh, dlv[i].p);
items.push_back({ang, rad, i});
}
if ((int)items.size() < 2) return false;
sort(items.begin(), items.end(), [](const Item &a, const Item &b) {
if (fabs(a.ang - b.ang) > 1e-12) return a.ang < b.ang;
return a.rad < b.rad;
});
int n = (int)items.size();
vector<int> ids(n), posOf(dlv.size(), -1);
for (int i = 0; i < n; ++i) {
ids[i] = items[i].id;
posOf[ids[i]] = i;
}
struct GroupInfo {
bool active = false;
vector<int> ids;
Trip trip;
double weight = 0.0;
double penalty = 0.0;
};
vector<GroupInfo> groups;
groups.reserve(n * 2);
vector<int> gidOf(dlv.size(), -1);
for (int id : ids) {
GroupInfo g;
g.active = true;
g.ids = {id};
g.trip = singleTrip[id];
g.weight = dlv[id].weight;
g.penalty = singlePenalty[id];
int gid = (int)groups.size();
groups.push_back(g);
gidOf[id] = gid;
}
struct Cand {
double save;
int a, b;
bool operator<(const Cand &o) const { return save < o.save; }
};
priority_queue<Cand> pq;
const int MAX_GROUP = 6;
int K = 35;
if (n > 3000) K = 24;
else if (n < 1000) K = 35;
auto tryPush = [&](int ga, int gb) {
if (ga == gb || ga < 0 || gb < 0) return;
if (ga >= (int)groups.size() || gb >= (int)groups.size()) return;
if (!groups[ga].active || !groups[gb].active) return;
if ((int)groups[ga].ids.size() + (int)groups[gb].ids.size() > MAX_GROUP) return;
if (groups[ga].weight + groups[gb].weight > cap + 1e-9) return;
vector<int> uni = groups[ga].ids;
uni.insert(uni.end(), groups[gb].ids.begin(), groups[gb].ids.end());
Trip tr;
if (!bestDirectTripNoZones(wh, uni, dlv, 0.0, tr)) return;
double pen = 0.10 * tr.energy + 0.05 * tr.duration;
double save = groups[ga].penalty + groups[gb].penalty - pen;
if (save > 1e-7) pq.push({save, ga, gb});
};
for (int i = 0; i < n; ++i) {
int gi = gidOf[ids[i]];
for (int off = 1; off <= K && off < n; ++off) {
int j = (i + off) % n;
int gj = gidOf[ids[j]];
tryPush(gi, gj);
}
}
while (!pq.empty()) {
Cand c = pq.top();
pq.pop();
int ga = c.a, gb = c.b;
if (ga == gb || ga < 0 || gb < 0 || ga >= (int)groups.size() || gb >= (int)groups.size()) continue;
if (!groups[ga].active || !groups[gb].active) continue;
if ((int)groups[ga].ids.size() + (int)groups[gb].ids.size() > MAX_GROUP) continue;
if (groups[ga].weight + groups[gb].weight > cap + 1e-9) continue;
vector<int> uni = groups[ga].ids;
uni.insert(uni.end(), groups[gb].ids.begin(), groups[gb].ids.end());
Trip tr;
if (!bestDirectTripNoZones(wh, uni, dlv, 0.0, tr)) continue;
double pen = 0.10 * tr.energy + 0.05 * tr.duration;
double save = groups[ga].penalty + groups[gb].penalty - pen;
if (save <= 1e-7) continue;
GroupInfo ng;
ng.active = true;
ng.ids = uni;
ng.trip = tr;
ng.weight = groups[ga].weight + groups[gb].weight;
ng.penalty = pen;
groups[ga].active = false;
groups[gb].active = false;
int newG = (int)groups.size();
groups.push_back(ng);
for (int id : uni) gidOf[id] = newG;
unordered_set<int> neigh;
neigh.reserve(4 * K + 8);
for (int id : uni) {
int p = posOf[id];
if (p < 0) continue;
for (int off = -K; off <= K; ++off) {
if (off == 0) continue;
int q = (p + off) % n;
if (q < 0) q += n;
int otherId = ids[q];
int og = gidOf[otherId];
if (og != newG && og >= 0 && groups[og].active) neigh.insert(og);
}
}
for (int og : neigh) tryPush(newG, og);
}
vector<int> active;
active.reserve(groups.size());
for (int g = 0; g < (int)groups.size(); ++g) {
if (groups[g].active) active.push_back(g);
}
sort(active.begin(), active.end(), [&](int a, int b) {
if (fabs(groups[a].trip.duration - groups[b].trip.duration) > 1e-9)
return groups[a].trip.duration > groups[b].trip.duration;
return groups[a].penalty > groups[b].penalty;
});
priority_queue<pair<double,int>, vector<pair<double,int>>, greater<pair<double,int>>> avail;
for (int i = 0; i < (int)drones.size(); ++i) {
drones[i].path.clear();
drones[i].t = 0.0;
drones[i].closed = false;
avail.push({0.0, i});
}
for (int g : active) {
auto [tm, di] = avail.top();
avail.pop();
DroneState &st = drones[di];
Step pickup = makeStep(wh, st.t, "PICKUP");
for (int id : groups[g].ids) pickup.deliveryIds.push_back(dlv[id].id);
st.path.push_back(pickup);
double curT = st.t;
for (const Leg &lg : groups[g].trip.legs) {
if (lg.action == "DELIVER") {
curT = appendMove(st.path, lg.path, curT, "DELIVER", dlv[lg.deliveryIndex].id);
} else {
curT = appendMove(st.path, lg.path, curT, "RETURN");
}
}
st.t = curT;
avail.push({st.t, di});
}
return true;
}
int main() {
ios::sync_with_stdio(false);
cin.tie(nullptr);
string input((istreambuf_iterator<char>(cin)), istreambuf_iterator<char>());
JVal root = Parser(input).parse();
double W = root["map_size"][0].asDouble();
double H = root["map_size"][1].asDouble();
Point wh{W / 2.0, H / 2.0};
vector<Zone> zones;
for (const JVal &zv : root.get("no_fly_zones").arr) {
Zone z;
z.shape = zv["shape"].asString();
if (z.shape == "circle") {
z.center = {zv["center"][0].asDouble(), zv["center"][1].asDouble()};
z.radius = zv["radius"].asDouble();
} else {
z.x1 = zv["corners"][0][0].asDouble();
z.y1 = zv["corners"][0][1].asDouble();
z.x2 = zv["corners"][1][0].asDouble();
z.y2 = zv["corners"][1][1].asDouble();
}
z.tStart = zv["T_start"].asDouble(0.0);
z.tEnd = zv["T_end"].asDouble(numeric_limits<double>::infinity());
zones.push_back(z);
}
vector<Delivery> dlv;
for (const JVal &dv : root.get("deliveries").arr) {
dlv.push_back({dv["id"].asString(), {dv["x"].asDouble(), dv["y"].asDouble()},
dv["weight"].asDouble(), dv["deadline"].asDouble()});
}
vector<Point> stations;
for (const JVal &sv : root.get("charging_stations").arr) {
stations.push_back({sv["x"].asDouble(), sv["y"].asDouble()});
}
vector<DroneState> drones;
int di = 0;
for (const JVal &dr : root.get("drones").arr) {
drones.push_back({di++, dr["id"].asString(), dr["max_payload"].asDouble(), 0.0, {}, false});
}
bool heavy = zones.size() > 45;
vector<Point> wps;
vector<vector<pair<int, double>>> wpG;
if (!heavy) {
wps = buildWaypoints(W, H, zones);
wpG = buildWaypointGraph(wps, zones);
}
unordered_map<string, CachedPath> memo;
memo.reserve(1 << 15);
auto getStaticPath = [&](Point a, Point b) -> CachedPath {
string key = pointKey(a) + "|" + pointKey(b);
auto it = memo.find(key);
if (it != memo.end()) return it->second;
CachedPath ans;
if (samePoint(a, b)) ans = {true, {a, b}, 0.0, 0.0, 0.0};
else if (heavy) ans = directPath(a, b, zones);
else ans = shortestSafePath(a, b, wps, wpG, zones);
memo[key] = ans;
return ans;
};
auto getPath = [&](Point a, Point b, double depart) -> CachedPath {
CachedPath direct = timedDirectPath(a, b, zones, depart);
if (direct.ok) return direct;
CachedPath stat = getStaticPath(a, b);
if (zones.size() <= 30 && dlv.size() <= 900) {
CachedPath w = waitDirectPath(a, b, zones, depart);
if (w.ok && (!stat.ok || w.duration + 0.5*w.len < stat.duration + 0.5*stat.len)) return w;
}
return stat;
};
vector<int> order(dlv.size());
for (int i = 0; i < (int)order.size(); ++i) order[i] = i;
sort(order.begin(), order.end(), [&](int a, int b) {
if (fabs(dlv[a].deadline - dlv[b].deadline) > EPS) return dlv[a].deadline < dlv[b].deadline;
return distPt(wh, dlv[a].p) < distPt(wh, dlv[b].p);
});
vector<char> assigned(dlv.size(), 0);
int lookahead = 40;
if (heavy || zones.size() > 45 || dlv.size() > 3500) lookahead = 0;
else if (zones.size() > 18 || dlv.size() > 1500) lookahead = 8;
else if (dlv.size() > 500 || zones.size() > 8) lookahead = 20;
double minW=1e100;for(const auto &x:dlv)minW=min(minW,x.weight);double cap0=drones.empty()?0:drones[0].cap;
if (zones.empty() && stations.empty() && !(dlv.size()>2500 && cap0/minW>5.5) && ((dlv.size()<2500?(runLargeNoZoneClarkeOptimizer(wh, dlv, drones)||runLargeNoZoneSweepOptimizer(wh, dlv, drones)):(runLargeNoZoneSweepOptimizer(wh, dlv, drones)||runLargeNoZoneClarkeOptimizer(wh, dlv, drones))))) {
cout << "{\"flight_manifest\":[";
bool firstDrone = true;
for (const DroneState &d : drones) {
if (d.path.empty()) continue;
if (!firstDrone) cout << ',';
firstDrone = false;
cout << "{\"drone_id\":\"" << esc(d.id) << "\",\"path\":[";
for (int i = 0; i < (int)d.path.size(); ++i) {
if (i) cout << ',';
writeStep(cout, d.path[i]);
}
cout << "]}";
}
cout << "]}\n";
return 0;
}
auto tryBundle = [&](const DroneState &st, int pos, vector<int> &bundle, Trip &trip) -> bool {
int seed = order[pos];
if (dlv[seed].weight > st.cap + EPS) return false;
bundle = {seed};
double totalW = dlv[seed].weight;
vector<pair<double,int>> candidates;
int end = min((int)order.size(), pos + lookahead + 1);
for (int k = pos + 1; k < end; ++k) {
int cand = order[k];
if (assigned[cand]) continue;
double w = dlv[cand].weight;
if (totalW + w > st.cap + EPS) continue;
double spatialDist = distPt(dlv[seed].p, dlv[cand].p);
candidates.push_back({spatialDist, cand});
}
if (lookahead > 0) {
for (int k = end; k < min((int)order.size(), pos + lookahead * 3); ++k) {
int cand = order[k];
if (assigned[cand]) continue;
double w = dlv[cand].weight;
if (totalW + w > st.cap + EPS) continue;
double spatialDist = distPt(dlv[seed].p, dlv[cand].p);
double whDist = distPt(wh, dlv[cand].p);
if (spatialDist < whDist * 1.5)
candidates.push_back({spatialDist, cand});
}
}
sort(candidates.begin(), candidates.end());
for (auto &[dist, cand] : candidates) {
double w = dlv[cand].weight;
if (totalW + w > st.cap + EPS) continue;
vector<int> trial = bundle;
trial.push_back(cand);
sort(trial.begin(), trial.end(), [&](int a, int b) {
if (fabs(dlv[a].deadline - dlv[b].deadline) > EPS) return dlv[a].deadline < dlv[b].deadline;
return dlv[a].weight > dlv[b].weight;
});
Trip temp;
if (makeTrip(wh, trial, dlv, st.t, getPath, temp) && tripOnTime(st, temp, dlv)) {
bundle = trial;
totalW += w;
}
}
sort(bundle.begin(), bundle.end(), [&](int a, int b) {
if (fabs(dlv[a].deadline - dlv[b].deadline) > EPS) return dlv[a].deadline < dlv[b].deadline;
return dlv[a].weight > dlv[b].weight;
});
if (bundle.size() <= 7) {
vector<int> cand = bundle;
sort(cand.begin(), cand.end());
bool ok = false;
vector<int> bestBundle;
Trip bestTrip;
double bestVal = numeric_limits<double>::infinity();
do {
Trip temp;
if (!makeTrip(wh, cand, dlv, st.t, getPath, temp) || !tripOnTime(st, temp, dlv))
continue;
double val = localTripPenalty(temp);
if (!ok || val < bestVal - 1e-9 ||
(fabs(val - bestVal) <= 1e-9 && temp.duration < bestTrip.duration)) {
ok = true;
bestVal = val;
bestBundle = cand;
bestTrip = temp;
}
} while (next_permutation(cand.begin(), cand.end()));
if (!ok) return false;
bundle = bestBundle;
trip = bestTrip;
return true;
}
{
Trip cur;
if (!makeTrip(wh, bundle, dlv, st.t, getPath, cur) || !tripOnTime(st, cur, dlv))
return false;
bool improved = true;
while (improved) {
improved = false;
for (int i = 0; i < (int)bundle.size() - 1; ++i) {
for (int j = i + 1; j < (int)bundle.size(); ++j) {
vector<int> trial = bundle;
reverse(trial.begin() + i, trial.begin() + j + 1);
Trip temp;
if (makeTrip(wh, trial, dlv, st.t, getPath, temp) && tripOnTime(st, temp, dlv)) {
if (localTripPenalty(temp) + 1e-9 < localTripPenalty(cur)) {
bundle = trial;
cur = temp;
improved = true;
}
}
}
}
}
trip = cur;
return true;
}
};
bool anyAssigned = true;
while (anyAssigned) {
anyAssigned = false;
for (int pos = 0; pos < (int)order.size(); ++pos) {
int seed = order[pos];
if (assigned[seed]) continue;
vector<int> candStates;
if (heavy || (zones.size() > 18 && dlv.size() > 1500) || dlv.size() > 5000) {
if (drones.empty()) break;
int best = -1;
for (int i = 0; i < (int)drones.size(); ++i) {
if (drones[i].closed) continue;
if (best == -1 || make_pair(drones[i].t, drones[i].idx) < make_pair(drones[best].t, drones[best].idx))
best = i;
}
if (best != -1) candStates.push_back(best);
} else {
for (int i = 0; i < (int)drones.size(); ++i)
if (!drones[i].closed) candStates.push_back(i);
}
bool found = false;
int bestDrone = -1;
vector<int> bestBundle;
Trip bestTrip;
tuple<int, double, double, int> bestVal;
for (int si : candStates) {
vector<int> bundle;
Trip trip;
if (!tryBundle(drones[si], pos, bundle, trip)) continue;
auto val = make_tuple(-(int)bundle.size(), drones[si].t + trip.duration, trip.energy, drones[si].idx);
if (!found || val < bestVal) {
found = true;
bestVal = val;
bestDrone = si;
bestBundle = bundle;
bestTrip = trip;
}
}
if (!found) continue;
DroneState &st = drones[bestDrone];
Step pickup = makeStep(wh, st.t, "PICKUP");
for (int id : bestBundle) pickup.deliveryIds.push_back(dlv[id].id);
st.path.push_back(pickup);
double curT = st.t;
for (const Leg &lg : bestTrip.legs) {
if (lg.action == "DELIVER") {
curT = appendMove(st.path, lg.path, curT, "DELIVER", dlv[lg.deliveryIndex].id);
assigned[lg.deliveryIndex] = 1;
} else {
curT = appendMove(st.path, lg.path, curT, "RETURN");
}
}
st.t = curT;
anyAssigned = true;
}
}
if (!stations.empty() && drones.size()==1 && dlv.size() <= (zones.empty()?700:250) && zones.size() <= 30) {
bool more=true;int rounds=0;
while(more && ++rounds<=8){more=false;int remCnt=0;for(int id:order)if(!assigned[id])++remCnt;if(remCnt<=1)break;
for(int pos=0;pos<(int)order.size();++pos){int id=order[pos];if(assigned[id])continue;bool found=false;int bestDrone=-1;Trip bestTrip;vector<int> bestBundle;pair<double,int> bestVal;
for(int i=0;i<(int)drones.size();++i){if(drones[i].closed||dlv[id].weight>drones[i].cap+EPS)continue;vector<int>bun={id};double tw=dlv[id].weight;int lim=min((int)order.size(),pos+max(6,lookahead+1));
for(int kk=pos+1;kk<lim;++kk){int c=order[kk];if(assigned[c]||tw+dlv[c].weight>drones[i].cap+EPS)continue;vector<int>tr=bun;tr.push_back(c);sort(tr.begin(),tr.end(),[&](int a,int b){if(fabs(dlv[a].deadline-dlv[b].deadline)>EPS)return dlv[a].deadline<dlv[b].deadline;return dlv[a].weight>dlv[b].weight;});Trip tt;if(makeRechargeTrip(wh,tr,stations,dlv,drones[i].t,getPath,tt)&&tripOnTime(drones[i],tt,dlv)){bun.swap(tr);tw+=dlv[c].weight;}}
if((int)bun.size()>=remCnt)continue;Trip trip;bool ok=false;if(bun.size()<=7){vector<int>cur=bun;sort(cur.begin(),cur.end());double bp=1e100;do{Trip tt;if(makeRechargeTrip(wh,cur,stations,dlv,drones[i].t,getPath,tt)&&tripOnTime(drones[i],tt,dlv)){double v=localTripPenalty(tt);if(v<bp){bp=v;trip=tt;ok=true;}}}while(next_permutation(cur.begin(),cur.end()));}else ok=makeRechargeTrip(wh,bun,stations,dlv,drones[i].t,getPath,trip)&&tripOnTime(drones[i],trip,dlv);if(!ok&&bun.size()==1&&drones.size()==1)ok=makePrechargeOne(wh,id,stations,dlv,drones[i].t,getPath,true,trip)&&tripOnTime(drones[i],trip,dlv);if(!ok||localTripPenalty(trip)>=99.0*bun.size())continue;pair<double,int> val={drones[i].t+trip.duration,drones[i].idx};if(!found||val<bestVal){found=true;bestVal=val;bestDrone=i;bestTrip=trip;bestBundle=bun;}}
if(!found)continue;DroneState&st=drones[bestDrone];Step pickup=makeStep(wh,st.t,"PICKUP");for(int x:bestBundle)pickup.deliveryIds.push_back(dlv[x].id);st.path.push_back(pickup);double curT=st.t;
int ci=0;for(const Leg&lg:bestTrip.legs){if(lg.action=="DELIVER"){curT=appendMove(st.path,lg.path,curT,"DELIVER",dlv[lg.deliveryIndex].id);assigned[lg.deliveryIndex]=1;}else if(lg.action=="CHARGE"){curT=appendMove(st.path,lg.path,curT,"CHARGE");curT+=(ci++?bestTrip.charge2:bestTrip.charge);st.path.push_back(makeStep(st.path.back().p,curT,"CHARGE_COMPLETE"));}else curT=appendMove(st.path,lg.path,curT,"RETURN");}
st.t=curT;more=true;break;}}}
if (!stations.empty()) {
bool stationAssigned = true;
while (stationAssigned) {
stationAssigned = false;
for (int pos = 0; pos < (int)order.size(); ++pos) {
int id = order[pos];
if (assigned[id]) continue;
bool found = false;
int bestDrone = -1;
Trip bestTrip;
pair<double, int> bestVal;
vector<int> bestBundle;
for (int i = 0; i < (int)drones.size(); ++i) {
if (drones[i].closed || dlv[id].weight > drones[i].cap + EPS) continue;
vector<int> bun = {id};
double tw = dlv[id].weight;
if (dlv.size() <= (zones.empty()?900:300) && zones.size() <= 30) {
int lim = min((int)order.size(), pos + max(8, lookahead + 1));
for (int kk = pos + 1; kk < lim; ++kk) {
int c = order[kk];
if (assigned[c] || tw + dlv[c].weight > drones[i].cap + EPS) continue;
vector<int> tr = bun; tr.push_back(c);
sort(tr.begin(), tr.end(), [&](int a, int b) {
if (fabs(dlv[a].deadline - dlv[b].deadline) > EPS) return dlv[a].deadline < dlv[b].deadline;
return dlv[a].weight > dlv[b].weight;
});
Trip tt;
if (makeFinalStationTrip(wh, tr, stations, dlv, drones[i].t, getPath, tt) && tripOnTime(drones[i], tt, dlv)) {
bun.swap(tr); tw += dlv[c].weight;
}
}
}
Trip trip; bool ok = false;
if (bun.size() <= 7) {
vector<int> cur = bun; sort(cur.begin(), cur.end()); double bp = 1e100;
do { Trip tt; if (makeFinalStationTrip(wh, cur, stations, dlv, drones[i].t, getPath, tt) && tripOnTime(drones[i], tt, dlv)) { double v = localTripPenalty(tt); if (v < bp) { bp = v; trip = tt; ok = true; } } } while (next_permutation(cur.begin(), cur.end()));
} else ok = makeFinalStationTrip(wh, bun, stations, dlv, drones[i].t, getPath, trip) && tripOnTime(drones[i], trip, dlv);
if (!ok && bun.size() == 1 && drones.size() == 1) ok = makePrechargeOne(wh, id, stations, dlv, drones[i].t, getPath, false, trip) && tripOnTime(drones[i], trip, dlv);
if (!ok || localTripPenalty(trip) >= 99.0 * bun.size()) continue;
pair<double, int> val = {drones[i].t + trip.duration, drones[i].idx};
if (!found || val < bestVal) {
found = true;
bestVal = val;
bestDrone = i;
bestTrip = trip;
bestBundle = bun;
}
}
if (!found) continue;
DroneState &st = drones[bestDrone];
Step pickup = makeStep(wh, st.t, "PICKUP");
for (int bid : bestBundle) pickup.deliveryIds.push_back(dlv[bid].id);
st.path.push_back(pickup);
double curT = st.t;
int ci2=0;
for (const Leg &lg : bestTrip.legs) {
if (lg.action == "DELIVER") {
curT = appendMove(st.path, lg.path, curT, "DELIVER", dlv[lg.deliveryIndex].id);
assigned[lg.deliveryIndex] = 1;
} else if (lg.action == "CHARGE") {
curT = appendMove(st.path, lg.path, curT, "CHARGE");
curT += (ci2++ ? bestTrip.charge2 : bestTrip.charge);
st.path.push_back(makeStep(st.path.back().p, curT, "CHARGE_COMPLETE"));
} else {
curT = appendMove(st.path, lg.path, curT, "RETURN");
}
}
st.t = curT;
st.closed = true;
stationAssigned = true;
}
}
}
{
unordered_map<string, int> idToIdx;
idToIdx.reserve(dlv.size() * 2 + 1);
for (int i = 0; i < (int)dlv.size(); ++i) idToIdx[dlv[i].id] = i;
for (DroneState &st : drones) {
if (st.path.empty() || st.path.back().action != "RETURN" || st.closed) continue;
int lastPickup = -1;
for (int i = (int)st.path.size() - 1; i >= 0; --i) {
if (st.path[i].action == "PICKUP") {
lastPickup = i;
break;
}
}
if (lastPickup < 0 || st.path[lastPickup].deliveryIds.empty()) continue;
double rem = 0.0;
for (const string &sid : st.path[lastPickup].deliveryIds) {
auto it = idToIdx.find(sid);
if (it != idToIdx.end()) rem += dlv[it->second].weight;
}
double energyBeforeReturn = 0.0;
int lastDeliverStep = -1;
Point prev = st.path[lastPickup].p;
for (int i = lastPickup + 1; i < (int)st.path.size(); ++i) {
double mv = distPt(prev, st.path[i].p);
energyBeforeReturn += mv * (1.0 + rem);
if (st.path[i].action == "DELIVER") {
auto it = idToIdx.find(st.path[i].deliveryId);
if (it != idToIdx.end()) rem -= dlv[it->second].weight;
if (rem < 1e-9) rem = 0.0;
lastDeliverStep = i;
energyBeforeReturn = energyBeforeReturn;
}
prev = st.path[i].p;
if (st.path[i].action == "RETURN") break;
}
if (lastDeliverStep < 0) continue;
rem = 0.0;
for (const string &sid : st.path[lastPickup].deliveryIds) {
auto it = idToIdx.find(sid);
if (it != idToIdx.end()) rem += dlv[it->second].weight;
}
energyBeforeReturn = 0.0;
prev = st.path[lastPickup].p;
for (int i = lastPickup + 1; i <= lastDeliverStep; ++i) {
double mv = distPt(prev, st.path[i].p);
energyBeforeReturn += mv * (1.0 + rem);
if (st.path[i].action == "DELIVER") {
auto it = idToIdx.find(st.path[i].deliveryId);
if (it != idToIdx.end()) rem -= dlv[it->second].weight;
if (rem < 1e-9) rem = 0.0;
}
prev = st.path[i].p;
}
double oldReturnLen = 0.0;
for (int i = lastDeliverStep + 1; i < (int)st.path.size(); ++i)
oldReturnLen += distPt(st.path[i - 1].p, st.path[i].p);
double oldReturnDur = st.path.back().t - st.path[lastDeliverStep].t;
double oldPenalty = 0.10 * oldReturnLen + 0.05 * oldReturnDur;
bool found = false;
CachedPath bestRoute;
double bestPenalty = oldPenalty;
Point from = st.path[lastDeliverStep].p;
double depart = st.path[lastDeliverStep].t;
auto considerFinalRoute = [&](const CachedPath &r) {
if (!r.ok) return;
if (energyBeforeReturn + r.len > BAT_CAP + 1e-6) return;
double pen = 0.10 * r.len + 0.05 * r.duration;
if (pen + 1e-7 < bestPenalty) {
bestPenalty = pen;
bestRoute = r;
found = true;
}
};
considerFinalRoute(waitDirectPath(from, wh, zones, depart));
for (const Point &station : stations) {
considerFinalRoute(getPath(from, station, depart));
considerFinalRoute(waitDirectPath(from, station, zones, depart));
}
if (found) {
st.path.resize(lastDeliverStep + 1);
double curT = st.path.back().t;
curT = appendMove(st.path, bestRoute, curT, "RETURN");
st.t = curT;
st.closed = true;
}
}
}
cout << "{\"flight_manifest\":[";
bool firstDrone = true;
for (const DroneState &d : drones) {
if (d.path.empty()) continue;
if (!firstDrone) cout << ',';
firstDrone = false;
cout << "{\"drone_id\":\"" << esc(d.id) << "\",\"path\":[";
for (int i = 0; i < (int)d.path.size(); ++i) {
if (i) cout << ',';
writeStep(cout, d.path[i]);
}
cout << "]}";
}
cout << "]}\n";
return 0;
}
