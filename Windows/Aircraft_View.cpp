#include "Aircraft_View.h"

#include "Theme.h"
#include "backend.h"
#include "glad/glad.h"
#include "imgui.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifndef KAYRA_ASSETS_DIR
#define KAYRA_ASSETS_DIR "../assets"
#endif

namespace AircraftView {
    namespace {
        // ---- Model orientation ----
        // The scene uses: nose along -Z, up along +Y, right wing along +X (this is also Blender's
        // default OBJ export: "Forward -Z, Up Y"). If assets/aircraft.obj points another way, turn it
        // with these (degrees, applied yaw, then pitch, then roll when the model is loaded).
        constexpr float kObjYawDeg   = 0.0f;
        constexpr float kObjPitchDeg = 0.0f;
        constexpr float kObjRollDeg  = 0.0f;
        constexpr float kModelSpan   = 5.0f;  // loaded models are scaled so their largest size is this (m)

        constexpr float kPi = 3.14159265358979f;
        constexpr int   kSamples = 4;         // MSAA

        // Scene units are meters. The airplane sits at the origin; the ground is drawn at the
        // vehicle's height above takeoff and scrolls with its position.
        constexpr float kGearHeight = 0.6f;   // ground clearance when on the ground
        constexpr float kMaxGroundDrop = 150.0f;
        constexpr float kGridMinor = 5.0f, kGridMajor = 25.0f, kGridExtent = 250.0f;

        // ---- Tiny math (column-major, like OpenGL) ----
        struct V3 { float x, y, z; };
        V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
        V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
        V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
        float Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
        V3 Cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
        V3 Normalize(V3 a) { const float l = std::sqrt(Dot(a, a)); return l > 0 ? a * (1.0f / l) : a; }

        struct M4 {
            float m[16];
            static M4 Identity() { M4 r{}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f; return r; }
        };
        M4 operator*(const M4& a, const M4& b)
        {
            M4 r{};
            for (int c = 0; c < 4; ++c)
                for (int rr = 0; rr < 4; ++rr) {
                    float s = 0.0f;
                    for (int k = 0; k < 4; ++k) s += a.m[k * 4 + rr] * b.m[c * 4 + k];
                    r.m[c * 4 + rr] = s;
                }
            return r;
        }
        V3 Transform(const M4& a, V3 v, float w = 1.0f)
        {
            return {a.m[0] * v.x + a.m[4] * v.y + a.m[8] * v.z + a.m[12] * w,
                    a.m[1] * v.x + a.m[5] * v.y + a.m[9] * v.z + a.m[13] * w,
                    a.m[2] * v.x + a.m[6] * v.y + a.m[10] * v.z + a.m[14] * w};
        }
        M4 RotX(float r) { M4 m = M4::Identity(); const float c = std::cos(r), s = std::sin(r); m.m[5] = c; m.m[6] = s; m.m[9] = -s; m.m[10] = c; return m; }
        M4 RotY(float r) { M4 m = M4::Identity(); const float c = std::cos(r), s = std::sin(r); m.m[0] = c; m.m[2] = -s; m.m[8] = s; m.m[10] = c; return m; }
        M4 RotZ(float r) { M4 m = M4::Identity(); const float c = std::cos(r), s = std::sin(r); m.m[0] = c; m.m[1] = s; m.m[4] = -s; m.m[5] = c; return m; }
        M4 Translate(V3 t) { M4 m = M4::Identity(); m.m[12] = t.x; m.m[13] = t.y; m.m[14] = t.z; return m; }
        M4 Perspective(float fovy, float aspect, float zn, float zf)
        {
            M4 m{};
            const float f = 1.0f / std::tan(fovy * 0.5f);
            m.m[0] = f / aspect; m.m[5] = f;
            m.m[10] = (zf + zn) / (zn - zf); m.m[11] = -1.0f;
            m.m[14] = 2.0f * zf * zn / (zn - zf);
            return m;
        }
        M4 LookAt(V3 eye, V3 at, V3 up)
        {
            const V3 f = Normalize(at - eye), s = Normalize(Cross(f, up)), u = Cross(s, f);
            M4 m = M4::Identity();
            m.m[0] = s.x; m.m[4] = s.y; m.m[8] = s.z;
            m.m[1] = u.x; m.m[5] = u.y; m.m[9] = u.z;
            m.m[2] = -f.x; m.m[6] = -f.y; m.m[10] = -f.z;
            m.m[12] = -Dot(s, eye); m.m[13] = -Dot(u, eye); m.m[14] = Dot(f, eye);
            return m;
        }
        // General 4x4 inverse (for the sky's view rays).
        M4 Inverse(const M4& a)
        {
            const float* m = a.m;
            M4 r;
            float* inv = r.m;
            inv[0]  =  m[5]*m[10]*m[15] - m[5]*m[11]*m[14] - m[9]*m[6]*m[15] + m[9]*m[7]*m[14] + m[13]*m[6]*m[11] - m[13]*m[7]*m[10];
            inv[4]  = -m[4]*m[10]*m[15] + m[4]*m[11]*m[14] + m[8]*m[6]*m[15] - m[8]*m[7]*m[14] - m[12]*m[6]*m[11] + m[12]*m[7]*m[10];
            inv[8]  =  m[4]*m[9]*m[15]  - m[4]*m[11]*m[13] - m[8]*m[5]*m[15] + m[8]*m[7]*m[13] + m[12]*m[5]*m[11] - m[12]*m[7]*m[9];
            inv[12] = -m[4]*m[9]*m[14]  + m[4]*m[10]*m[13] + m[8]*m[5]*m[14] - m[8]*m[6]*m[13] - m[12]*m[5]*m[10] + m[12]*m[6]*m[9];
            inv[1]  = -m[1]*m[10]*m[15] + m[1]*m[11]*m[14] + m[9]*m[2]*m[15] - m[9]*m[3]*m[14] - m[13]*m[2]*m[11] + m[13]*m[3]*m[10];
            inv[5]  =  m[0]*m[10]*m[15] - m[0]*m[11]*m[14] - m[8]*m[2]*m[15] + m[8]*m[3]*m[14] + m[12]*m[2]*m[11] - m[12]*m[3]*m[10];
            inv[9]  = -m[0]*m[9]*m[15]  + m[0]*m[11]*m[13] + m[8]*m[1]*m[15] - m[8]*m[3]*m[13] - m[12]*m[1]*m[11] + m[12]*m[3]*m[9];
            inv[13] =  m[0]*m[9]*m[14]  - m[0]*m[10]*m[13] - m[8]*m[1]*m[14] + m[8]*m[2]*m[13] + m[12]*m[1]*m[10] - m[12]*m[2]*m[9];
            inv[2]  =  m[1]*m[6]*m[15]  - m[1]*m[7]*m[14]  - m[5]*m[2]*m[15] + m[5]*m[3]*m[14] + m[13]*m[2]*m[7]  - m[13]*m[3]*m[6];
            inv[6]  = -m[0]*m[6]*m[15]  + m[0]*m[7]*m[14]  + m[4]*m[2]*m[15] - m[4]*m[3]*m[14] - m[12]*m[2]*m[7]  + m[12]*m[3]*m[6];
            inv[10] =  m[0]*m[5]*m[15]  - m[0]*m[7]*m[13]  - m[4]*m[1]*m[15] + m[4]*m[3]*m[13] + m[12]*m[1]*m[7]  - m[12]*m[3]*m[5];
            inv[14] = -m[0]*m[5]*m[14]  + m[0]*m[6]*m[13]  + m[4]*m[1]*m[14] - m[4]*m[2]*m[13] - m[12]*m[1]*m[6]  + m[12]*m[2]*m[5];
            inv[3]  = -m[1]*m[6]*m[11]  + m[1]*m[7]*m[10]  + m[5]*m[2]*m[11] - m[5]*m[3]*m[10] - m[9]*m[2]*m[7]   + m[9]*m[3]*m[6];
            inv[7]  =  m[0]*m[6]*m[11]  - m[0]*m[7]*m[10]  - m[4]*m[2]*m[11] + m[4]*m[3]*m[10] + m[8]*m[2]*m[7]   - m[8]*m[3]*m[6];
            inv[11] = -m[0]*m[5]*m[11]  + m[0]*m[7]*m[9]   + m[4]*m[1]*m[11] - m[4]*m[3]*m[9]  - m[8]*m[1]*m[7]   + m[8]*m[3]*m[5];
            inv[15] =  m[0]*m[5]*m[10]  - m[0]*m[6]*m[9]   - m[4]*m[1]*m[10] + m[4]*m[2]*m[9]  + m[8]*m[1]*m[6]   - m[8]*m[2]*m[5];
            const float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
            const float id = det != 0.0f ? 1.0f / det : 0.0f;
            for (float& v : r.m) v *= id;
            return r;
        }
        // Body attitude -> scene rotation (heading clockwise from north = -Z, nose up and right wing down positive).
        M4 Attitude(float roll_deg, float pitch_deg, float yaw_deg)
        {
            const float d = kPi / 180.0f;
            return RotY(-yaw_deg * d) * RotX(pitch_deg * d) * RotZ(-roll_deg * d);
        }

        // ---- Mesh building: interleaved position, normal, color ----
        struct Mesh {
            std::vector<float> data;
            int Count() const { return int(data.size() / 9); }
            void Vertex(V3 p, V3 n, V3 c)
            {
                const float v[9] = {p.x, p.y, p.z, n.x, n.y, n.z, c.x, c.y, c.z};
                data.insert(data.end(), v, v + 9);
            }
            // Flat triangle. With `inside` given, the normal is turned away from it (convex shapes).
            void Tri(V3 a, V3 b, V3 c, V3 color, const V3* inside = nullptr)
            {
                V3 n = Normalize(Cross(b - a, c - a));
                if (inside && Dot(n, (a + b + c) * (1.0f / 3.0f) - *inside) < 0.0f) { std::swap(b, c); n = n * -1.0f; }
                Vertex(a, n, color); Vertex(b, n, color); Vertex(c, n, color);
            }
            // Smooth-shaded quad strip piece (normals given per corner).
            void SmoothQuad(V3 a, V3 b, V3 c, V3 d, V3 na, V3 nb, V3 nc, V3 nd, V3 color)
            {
                Vertex(a, na, color); Vertex(b, nb, color); Vertex(c, nc, color);
                Vertex(a, na, color); Vertex(c, nc, color); Vertex(d, nd, color);
            }
            void Box(V3 center, V3 size, V3 color)
            {
                const V3 h = size * 0.5f;
                V3 p[8];
                for (int i = 0; i < 8; ++i)
                    p[i] = center + V3{(i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z};
                const int f[6][4] = {{0, 1, 3, 2}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 3, 7, 5}};
                for (const auto& q : f) {
                    Tri(p[q[0]], p[q[1]], p[q[2]], color, &center);
                    Tri(p[q[0]], p[q[2]], p[q[3]], color, &center);
                }
            }
            // A body of revolution-like shape along Z: elliptical sections (z, half width, half height, y center).
            struct Section { float z, rx, ry, cy; };
            void Loft(const std::vector<Section>& s, V3 color, int segments = 16)
            {
                auto P = [&](const Section& k, int i) {
                    const float a = 2.0f * kPi * float(i) / float(segments);
                    return V3{k.rx * std::cos(a), k.cy + k.ry * std::sin(a), k.z};
                };
                auto N = [&](const Section& k, int i) {
                    const float a = 2.0f * kPi * float(i) / float(segments);
                    return Normalize(V3{std::cos(a) / std::max(k.rx, 1e-3f), std::sin(a) / std::max(k.ry, 1e-3f), 0.0f});
                };
                for (size_t j = 0; j + 1 < s.size(); ++j)
                    for (int i = 0; i < segments; ++i)
                        SmoothQuad(P(s[j], i), P(s[j], i + 1), P(s[j + 1], i + 1), P(s[j + 1], i),
                                   N(s[j], i), N(s[j], i + 1), N(s[j + 1], i + 1), N(s[j + 1], i), color);
            }
            // Tapered flat surface (wing, tailplane, fin). Root and tip are given by their leading-edge
            // point, chord and thickness; the surface runs from root to tip.
            void Panel(V3 root_le, float root_chord, V3 tip_le, float tip_chord, float thick, V3 color, bool vertical = false)
            {
                const V3 rte = root_le + V3{0, 0, root_chord}, tte = tip_le + V3{0, 0, tip_chord};
                const float rt = thick * 0.5f, tt = thick * 0.5f * (tip_chord / root_chord);
                const V3 off_r = vertical ? V3{rt, 0, 0} : V3{0, rt, 0};
                const V3 off_t = vertical ? V3{tt, 0, 0} : V3{0, tt, 0};
                // 8 corners: root LE/TE, tip LE/TE, each on both faces
                const V3 p[8] = {root_le + off_r, rte + off_r * 0.3f, tte + off_t * 0.3f, tip_le + off_t,
                                 root_le - off_r, rte - off_r * 0.3f, tte - off_t * 0.3f, tip_le - off_t};
                const V3 c = (root_le + rte + tip_le + tte) * 0.25f;
                const int f[6][4] = {{0, 1, 2, 3}, {4, 5, 6, 7}, {0, 3, 7, 4}, {1, 2, 6, 5}, {0, 1, 5, 4}, {3, 2, 6, 7}};
                for (const auto& q : f) {
                    Tri(p[q[0]], p[q[1]], p[q[2]], color, &c);
                    Tri(p[q[0]], p[q[2]], p[q[3]], color, &c);
                }
            }
        };

        // Built-in airplane (nose -Z, up +Y, right wing +X), 5 m span: a small high-wing trainer.
        Mesh BuiltInAirplane()
        {
            Mesh m;
            const V3 body{0.88f, 0.90f, 0.93f}, wing{0.80f, 0.83f, 0.87f}, accent{0.16f, 0.48f, 0.96f};
            const V3 glass{0.10f, 0.16f, 0.26f}, red{0.95f, 0.22f, 0.20f}, green{0.20f, 0.85f, 0.35f}, dark{0.18f, 0.19f, 0.21f};

            // Fuselage: rounded nose, full cabin, long tapering tail boom
            m.Loft({{-2.05f, 0.05f, 0.05f, 0.00f}, {-1.95f, 0.22f, 0.22f, 0.00f}, {-1.70f, 0.32f, 0.33f, 0.02f},
                    {-1.00f, 0.36f, 0.40f, 0.05f}, {-0.20f, 0.36f, 0.40f, 0.06f}, {0.50f, 0.28f, 0.30f, 0.08f},
                    {1.40f, 0.15f, 0.17f, 0.14f}, {2.25f, 0.07f, 0.09f, 0.20f}, {2.40f, 0.01f, 0.01f, 0.20f}}, body);
            // Canopy
            m.Loft({{-1.25f, 0.02f, 0.02f, 0.38f}, {-1.05f, 0.24f, 0.14f, 0.40f}, {-0.55f, 0.27f, 0.18f, 0.42f},
                    {-0.05f, 0.20f, 0.10f, 0.42f}, {0.25f, 0.02f, 0.02f, 0.42f}}, glass);
            // Accent stripe along the fuselage
            m.Loft({{-1.60f, 0.335f, 0.06f, -0.05f}, {0.40f, 0.300f, 0.05f, -0.03f}, {1.60f, 0.145f, 0.03f, 0.08f}}, accent, 12);

            // Wing: high wing, slight taper, 3 deg dihedral
            const float dihedral = std::tan(3.0f * kPi / 180.0f);
            m.Panel({0.0f, 0.42f, -0.75f}, 0.95f, {2.5f, 0.42f + 2.5f * dihedral, -0.62f}, 0.65f, 0.12f, wing);
            m.Panel({0.0f, 0.42f, -0.75f}, 0.95f, {-2.5f, 0.42f + 2.5f * dihedral, -0.62f}, 0.65f, 0.12f, wing);
            // Navigation lights (left red, right green)
            m.Box({-2.52f, 0.55f, -0.50f}, {0.06f, 0.08f, 0.20f}, red);
            m.Box({2.52f, 0.55f, -0.50f}, {0.06f, 0.08f, 0.20f}, green);

            // Tail
            m.Panel({0.0f, 0.20f, 1.75f}, 0.55f, {0.95f, 0.20f, 1.95f}, 0.35f, 0.06f, wing);
            m.Panel({0.0f, 0.20f, 1.75f}, 0.55f, {-0.95f, 0.20f, 1.95f}, 0.35f, 0.06f, wing);
            m.Panel({0.0f, 0.22f, 1.60f}, 0.75f, {0.0f, 0.95f, 2.05f}, 0.38f, 0.06f, accent, true);

            // Landing gear
            m.Box({0.0f, -0.40f, -1.45f}, {0.04f, 0.30f, 0.04f}, dark);
            m.Box({0.0f, -0.55f, -1.45f}, {0.06f, 0.16f, 0.16f}, dark);
            for (float s : {-1.0f, 1.0f}) {
                m.Box({0.42f * s, -0.40f, -0.30f}, {0.40f, 0.04f, 0.06f}, dark);
                m.Box({0.62f * s, -0.52f, -0.30f}, {0.08f, 0.18f, 0.18f}, dark);
            }
            // Spinner
            m.Loft({{-2.22f, 0.01f, 0.01f, 0.0f}, {-2.12f, 0.08f, 0.08f, 0.0f}, {-2.02f, 0.10f, 0.10f, 0.0f}}, dark, 12);
            return m;
        }

        // Two-blade propeller in the XY plane, centered on the origin (placed at the nose when drawn).
        Mesh Propeller()
        {
            Mesh m;
            const V3 c{0.12f, 0.13f, 0.15f};
            m.Panel({0.05f, 0.0f, -0.04f}, 0.09f, {0.80f, 0.0f, -0.03f}, 0.05f, 0.03f, c, false);
            m.Panel({-0.05f, 0.0f, -0.04f}, 0.09f, {-0.80f, 0.0f, -0.03f}, 0.05f, 0.03f, c, false);
            // The panels lie flat in XZ; stand them up into the XY (prop) plane.
            const M4 r = RotX(kPi * 0.5f);
            for (size_t i = 0; i < m.data.size(); i += 9) {
                const V3 p = Transform(r, {m.data[i], m.data[i + 1], m.data[i + 2]});
                const V3 n = Transform(r, {m.data[i + 3], m.data[i + 4], m.data[i + 5]}, 0.0f);
                m.data[i] = p.x; m.data[i + 1] = p.y; m.data[i + 2] = p.z;
                m.data[i + 3] = n.x; m.data[i + 4] = n.y; m.data[i + 5] = n.z;
            }
            return m;
        }

        // Faint disc shown when the propeller spins fast (motion blur).
        Mesh PropDisc()
        {
            Mesh m;
            const int n = 32;
            const V3 c{1, 1, 1}, nz{0, 0, -1};
            for (int i = 0; i < n; ++i) {
                const float a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
                m.Vertex({0, 0, 0}, nz, c);
                m.Vertex({0.8f * std::cos(a0), 0.8f * std::sin(a0), 0}, nz, c);
                m.Vertex({0.8f * std::cos(a1), 0.8f * std::sin(a1), 0}, nz, c);
            }
            return m;
        }

        // Minimal OBJ reader: "v" positions and "f" faces (any vertex count, any v/vt/vn form).
        bool LoadObj(const std::string& path, Mesh& out)
        {
            std::ifstream file(path);
            if (!file) return false;
            std::vector<V3> pos;
            std::vector<std::vector<int>> faces;
            std::string line;
            while (std::getline(file, line)) {
                std::istringstream ss(line);
                std::string tag;
                ss >> tag;
                if (tag == "v") {
                    V3 p{};
                    ss >> p.x >> p.y >> p.z;
                    pos.push_back(p);
                }
                else if (tag == "f") {
                    std::vector<int> face;
                    std::string tok;
                    while (ss >> tok) {
                        const int idx = std::atoi(tok.c_str());  // stops at the first '/'
                        face.push_back(idx < 0 ? int(pos.size()) + idx : idx - 1);
                    }
                    if (face.size() >= 3) faces.push_back(face);
                }
            }
            if (pos.empty() || faces.empty()) return false;

            // Center, scale and orient
            V3 lo{FLT_MAX, FLT_MAX, FLT_MAX}, hi{-FLT_MAX, -FLT_MAX, -FLT_MAX};
            for (const V3& p : pos) {
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
            }
            const V3 center = (lo + hi) * 0.5f;
            const float extent = std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z});
            const float scale = extent > 0.0f ? kModelSpan / extent : 1.0f;
            const M4 fix = Attitude(kObjRollDeg, kObjPitchDeg, kObjYawDeg);
            for (V3& p : pos) p = Transform(fix, (p - center) * scale);

            const V3 color{0.84f, 0.86f, 0.90f};
            for (const auto& f : faces)
                for (size_t i = 1; i + 1 < f.size(); ++i) {
                    const int a = f[0], b = f[i], c = f[i + 1];
                    if (a < 0 || b < 0 || c < 0 || a >= int(pos.size()) || b >= int(pos.size()) || c >= int(pos.size()))
                        continue;
                    out.Tri(pos[a], pos[b], pos[c], color);
                }
            return out.Count() > 0;
        }

        // Ground grid in the XZ plane at y = 0 (moved into place when drawn). Colors come from uniforms.
        Mesh GridLines(float step)
        {
            Mesh m;
            const V3 up{0, 1, 0}, c{1, 1, 1};
            const float ext = kGridExtent;
            for (float t = -ext; t <= ext + 0.01f; t += step) {
                m.Vertex({t, 0, -ext}, up, c); m.Vertex({t, 0, ext}, up, c);
                m.Vertex({-ext, 0, t}, up, c); m.Vertex({ext, 0, t}, up, c);
            }
            return m;
        }

        // ---- GL objects ----
        struct GpuMesh {
            GLuint vao = 0, vbo = 0;
            int count = 0;
            void Upload(const Mesh& m)
            {
                if (!vao) { glGenVertexArrays(1, &vao); glGenBuffers(1, &vbo); }
                glBindVertexArray(vao);
                glBindBuffer(GL_ARRAY_BUFFER, vbo);
                glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(m.data.size() * sizeof(float)), m.data.data(), GL_STATIC_DRAW);
                for (int i = 0; i < 3; ++i) {
                    glEnableVertexAttribArray(GLuint(i));
                    glVertexAttribPointer(GLuint(i), 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void*)(uintptr_t(i) * 3 * sizeof(float)));
                }
                glBindVertexArray(0);
                count = m.Count();
            }
            void Draw(GLenum mode) const
            {
                glBindVertexArray(vao);
                glDrawArrays(mode, 0, count);
            }
            void Free()
            {
                if (vbo) glDeleteBuffers(1, &vbo);
                if (vao) glDeleteVertexArrays(1, &vao);
                vao = vbo = 0;
            }
        };

        // Scene shader
        GLuint g_program = 0;
        GLint  u_mvp = -1, u_model = -1, u_lit = -1, u_color = -1, u_eye = -1, u_fog = -1, u_fog_range = -1;
        // Sky shader (full-screen triangle; sky and distant ground from the view ray)
        GLuint g_sky = 0, g_empty_vao = 0;
        GLint  us_inv_vp = -1, us_eye = -1, us_zenith = -1, us_horizon = -1, us_ground = -1, us_ground_far = -1;

        GpuMesh g_airplane, g_prop, g_disc, g_grid_minor, g_grid_major, g_line;
        bool    g_builtin_model = true;
        bool    g_init_done = false, g_init_failed = false;
        std::string g_model_name;

        // Framebuffers: multisampled one to draw into, resolved into a texture for ImGui.
        GLuint g_msaa_fbo = 0, g_msaa_color = 0, g_msaa_depth = 0;
        GLuint g_fbo = 0, g_tex = 0;
        int    g_fb_w = 0, g_fb_h = 0;

        // Camera: orbit around the airplane; azimuth is relative to the heading when following it.
        struct CameraPreset { const char* name; float az, el, dist; };
        constexpr CameraPreset kPresets[] = {
            {"Chase", 0.35f, 0.28f, 12.0f},
            {"Side",  kPi * 0.5f, 0.05f, 11.0f},
            {"Front", kPi, 0.12f, 11.0f},
            {"Top",   0.0f, 1.45f, 16.0f},
        };
        float g_cam_az = kPresets[0].az, g_cam_el = kPresets[0].el, g_cam_dist = kPresets[0].dist;
        float g_target_az = g_cam_az, g_target_el = g_cam_el, g_target_dist = g_cam_dist;  // presets glide there
        bool  g_follow_heading = true;
        bool  g_show_ground = true;

        // Smoothed state (telemetry arrives at a few Hz to tens of Hz; frames are smoother than that)
        float  g_roll = 0, g_pitch = 0, g_heading = 0, g_alt = 0, g_prop_angle = 0, g_prop_speed = 0;
        bool   g_have_ref = false;
        double g_ref_lat = 0, g_ref_lon = 0;
        float  g_north_m = 0, g_east_m = 0;

        GLuint Compile(GLenum type, const char* src)
        {
            const GLuint s = glCreateShader(type);
            glShaderSource(s, 1, &src, nullptr);
            glCompileShader(s);
            GLint ok = 0;
            glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
            if (!ok) {
                char log[1024];
                glGetShaderInfoLog(s, sizeof(log), nullptr, log);
                std::printf("[3d view] shader error: %s\n", log);
            }
            return s;
        }

        GLuint Link(const char* vs_src, const char* fs_src, bool mesh_attribs)
        {
            const GLuint vs = Compile(GL_VERTEX_SHADER, vs_src), fs = Compile(GL_FRAGMENT_SHADER, fs_src);
            const GLuint p = glCreateProgram();
            glAttachShader(p, vs);
            glAttachShader(p, fs);
            if (mesh_attribs) {
                glBindAttribLocation(p, 0, "aPos");
                glBindAttribLocation(p, 1, "aNormal");
                glBindAttribLocation(p, 2, "aColor");
            }
            glLinkProgram(p);
            glDeleteShader(vs);
            glDeleteShader(fs);
            GLint ok = 0;
            glGetProgramiv(p, GL_LINK_STATUS, &ok);
            if (!ok) { glDeleteProgram(p); return 0; }
            return p;
        }

        bool Init()
        {
            static const char* kVs = R"(#version 150
in vec3 aPos;
in vec3 aNormal;
in vec3 aColor;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;
void main() {
    vNormal = mat3(uModel) * aNormal;
    vColor = aColor;
    vWorld = (uModel * vec4(aPos, 1.0)).xyz;
    gl_Position = uMVP * vec4(aPos, 1.0);
})";
            static const char* kFs = R"(#version 150
in vec3 vNormal;
in vec3 vColor;
in vec3 vWorld;
uniform float uLit;        // 1 = shaded, 0 = flat color
uniform vec4  uColor;      // a > 0: use this color and alpha instead of the vertex color
uniform vec3  uEye;
uniform vec3  uFog;
uniform vec2  uFogRange;   // start, end (m)
out vec4 fragColor;
void main() {
    vec3 base = uColor.a > 0.0 ? uColor.rgb : vColor;
    float alpha = uColor.a > 0.0 ? uColor.a : 1.0;
    vec3 n = normalize(vNormal);
    if (!gl_FrontFacing) n = -n;                 // two-sided: works with any face winding
    vec3 l = normalize(vec3(0.35, 1.0, 0.45));
    vec3 v = normalize(uEye - vWorld);
    float diff = max(dot(n, l), 0.0);
    float spec = pow(max(dot(n, normalize(l + v)), 0.0), 32.0) * 0.35;
    float sky = 0.5 + 0.5 * n.y;                 // hemisphere ambient: brighter from above
    vec3 lit = base * (0.30 + 0.20 * sky + 0.60 * diff) + vec3(spec);
    vec3 c = mix(base, lit, uLit);
    float f = clamp((distance(uEye, vWorld) - uFogRange.x) / (uFogRange.y - uFogRange.x), 0.0, 1.0);
    fragColor = vec4(mix(c, uFog, f), alpha * (1.0 - f * (1.0 - uLit)));
})";
            static const char* kSkyVs = R"(#version 150
out vec2 vNdc;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2) * 2.0 - 1.0;   // full-screen triangle
    vNdc = p;
    gl_Position = vec4(p, 0.9999, 1.0);
})";
            static const char* kSkyFs = R"(#version 150
in vec2 vNdc;
uniform mat4 uInvVP;
uniform vec3 uEye;
uniform vec3 uZenith, uHorizon, uGround, uGroundFar;
out vec4 fragColor;
void main() {
    vec4 p = uInvVP * vec4(vNdc, 1.0, 1.0);
    vec3 dir = normalize(p.xyz / p.w - uEye);
    vec3 c;
    if (dir.y >= 0.0) c = mix(uHorizon, uZenith, pow(dir.y, 0.55));
    else              c = mix(uGroundFar, uGround, pow(-dir.y, 0.5));
    // soft glow along the horizon line
    c += uHorizon * 0.18 * exp(-abs(dir.y) * 40.0);
    fragColor = vec4(c, 1.0);
})";
            g_program = Link(kVs, kFs, true);
            g_sky = Link(kSkyVs, kSkyFs, false);
            if (!g_program || !g_sky) {
                std::printf("[3d view] shader link failed; the 3D view is disabled\n");
                return false;
            }
            u_mvp = glGetUniformLocation(g_program, "uMVP");
            u_model = glGetUniformLocation(g_program, "uModel");
            u_lit = glGetUniformLocation(g_program, "uLit");
            u_color = glGetUniformLocation(g_program, "uColor");
            u_eye = glGetUniformLocation(g_program, "uEye");
            u_fog = glGetUniformLocation(g_program, "uFog");
            u_fog_range = glGetUniformLocation(g_program, "uFogRange");
            us_inv_vp = glGetUniformLocation(g_sky, "uInvVP");
            us_eye = glGetUniformLocation(g_sky, "uEye");
            us_zenith = glGetUniformLocation(g_sky, "uZenith");
            us_horizon = glGetUniformLocation(g_sky, "uHorizon");
            us_ground = glGetUniformLocation(g_sky, "uGround");
            us_ground_far = glGetUniformLocation(g_sky, "uGroundFar");
            glGenVertexArrays(1, &g_empty_vao);

            Mesh airplane;
            const std::string obj = std::string(KAYRA_ASSETS_DIR) + "/aircraft.obj";
            if (LoadObj(obj, airplane)) {
                g_model_name = "aircraft.obj";
                g_builtin_model = false;
                std::printf("[3d view] loaded %s (%d triangles)\n", obj.c_str(), airplane.Count() / 3);
            }
            else {
                airplane = BuiltInAirplane();
                g_model_name = "built-in model";
                g_builtin_model = true;
                std::printf("[3d view] no assets/aircraft.obj, showing the built-in airplane\n");
            }
            g_airplane.Upload(airplane);
            g_prop.Upload(Propeller());
            g_disc.Upload(PropDisc());
            g_grid_minor.Upload(GridLines(kGridMinor));
            g_grid_major.Upload(GridLines(kGridMajor));
            Mesh line;  // unit vertical line (0..1 in Y), scaled to the altitude
            line.Vertex({0, 0, 0}, {0, 1, 0}, {1, 1, 1});
            line.Vertex({0, 1, 0}, {0, 1, 0}, {1, 1, 1});
            g_line.Upload(line);
            return true;
        }

        void FreeFramebuffers()
        {
            if (g_msaa_fbo) glDeleteFramebuffers(1, &g_msaa_fbo);
            if (g_msaa_color) glDeleteRenderbuffers(1, &g_msaa_color);
            if (g_msaa_depth) glDeleteRenderbuffers(1, &g_msaa_depth);
            if (g_fbo) glDeleteFramebuffers(1, &g_fbo);
            if (g_tex) glDeleteTextures(1, &g_tex);
            g_msaa_fbo = g_msaa_color = g_msaa_depth = g_fbo = g_tex = 0;
            g_fb_w = g_fb_h = 0;
        }

        void EnsureFramebuffers(int w, int h)
        {
            if (w == g_fb_w && h == g_fb_h && g_fbo) return;
            FreeFramebuffers();
            g_fb_w = w; g_fb_h = h;

            glGenRenderbuffers(1, &g_msaa_color);
            glBindRenderbuffer(GL_RENDERBUFFER, g_msaa_color);
            glRenderbufferStorageMultisample(GL_RENDERBUFFER, kSamples, GL_RGBA8, w, h);
            glGenRenderbuffers(1, &g_msaa_depth);
            glBindRenderbuffer(GL_RENDERBUFFER, g_msaa_depth);
            glRenderbufferStorageMultisample(GL_RENDERBUFFER, kSamples, GL_DEPTH_COMPONENT24, w, h);
            glBindRenderbuffer(GL_RENDERBUFFER, 0);
            glGenFramebuffers(1, &g_msaa_fbo);
            glBindFramebuffer(GL_FRAMEBUFFER, g_msaa_fbo);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, g_msaa_color);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, g_msaa_depth);

            glGenTextures(1, &g_tex);
            glBindTexture(GL_TEXTURE_2D, g_tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glBindTexture(GL_TEXTURE_2D, 0);
            glGenFramebuffers(1, &g_fbo);
            glBindFramebuffer(GL_FRAMEBUFFER, g_fbo);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, g_tex, 0);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
        }

        float Finite(float v, float fallback = 0.0f) { return std::isfinite(v) ? v : fallback; }

        // Exponential smoothing; `wrap` handles angles (shortest way around 360).
        float Smooth(float current, float target, float k, bool wrap = false)
        {
            float d = target - current;
            if (wrap) d = std::remainder(d, 360.0f);
            float r = current + d * k;
            if (wrap) r = std::fmod(r + 360.0f, 360.0f);
            return r;
        }

        // Reads telemetry and advances the smoothed state by one frame.
        void UpdateState()
        {
            const float dt = std::min(ImGui::GetIO().DeltaTime, 0.1f);
            const float k = 1.0f - std::exp(-dt * 10.0f);
            g_roll    = Smooth(g_roll, Finite(backend::Attitude_roll_deg), k);
            g_pitch   = Smooth(g_pitch, Finite(backend::Attitude_pitch_deg), k);
            g_heading = Smooth(g_heading, Finite(backend::Heading_deg), k, true);
            g_alt     = Smooth(g_alt, std::max(0.0f, Finite(backend::Position_relative_altitude)), k);

            // Position -> local meters (ground scroll)
            const double lat = backend::Position_latitude, lon = backend::Position_longitude;
            if (std::isfinite(lat) && std::isfinite(lon) && (lat != 0.0 || lon != 0.0)) {
                if (!g_have_ref) { g_ref_lat = lat; g_ref_lon = lon; g_have_ref = true; }
                const float n = float((lat - g_ref_lat) * 111320.0);
                const float e = float((lon - g_ref_lon) * 111320.0 * std::cos(g_ref_lat * kPi / 180.0));
                g_north_m = Smooth(g_north_m, n, k);
                g_east_m  = Smooth(g_east_m, e, k);
            }

            // Propeller: spins with throttle (idle when armed, stopped when disarmed)
            const float throttle = std::clamp(Finite(backend::Throttle_percent), 0.0f, 100.0f);
            const float target = backend::Is_armed ? 8.0f + throttle * 0.9f : 0.0f;  // rev/s (visual)
            g_prop_speed = Smooth(g_prop_speed, target, 1.0f - std::exp(-dt * 2.0f));
            g_prop_angle = std::fmod(g_prop_angle + g_prop_speed * dt * 2.0f * kPi, 2.0f * kPi);

            // Camera glides to a chosen preset
            const float kc = 1.0f - std::exp(-dt * 6.0f);
            g_cam_az += std::remainder(g_target_az - g_cam_az, 2.0f * kPi) * kc;
            g_cam_el += (g_target_el - g_cam_el) * kc;
            g_cam_dist += (g_target_dist - g_cam_dist) * kc;
        }

        struct SceneColors { V3 zenith, horizon, ground, ground_far, grid_minor, grid_major; };
        SceneColors Colors()
        {
            if (Theme::P().dark)
                return {{0.07f, 0.11f, 0.20f}, {0.30f, 0.40f, 0.55f}, {0.08f, 0.09f, 0.09f}, {0.17f, 0.19f, 0.21f},
                        {0.22f, 0.25f, 0.28f}, {0.34f, 0.38f, 0.43f}};
            return {{0.40f, 0.62f, 0.90f}, {0.84f, 0.90f, 0.96f}, {0.62f, 0.66f, 0.60f}, {0.76f, 0.80f, 0.78f},
                    {0.55f, 0.58f, 0.55f}, {0.42f, 0.45f, 0.43f}};
        }

        void SetObject(const M4& vp, const M4& model, float lit, const float* color4)
        {
            const M4 mvp = vp * model;
            glUniformMatrix4fv(u_mvp, 1, GL_FALSE, mvp.m);
            glUniformMatrix4fv(u_model, 1, GL_FALSE, model.m);
            glUniform1f(u_lit, lit);
            static const float none[4] = {0, 0, 0, 0};
            glUniform4fv(u_color, 1, color4 ? color4 : none);
        }

        // Draws the scene into the texture. Returns the view-projection (for the overlay labels).
        M4 RenderScene(int w, int h, float& ground_y_out)
        {
            GLint prev_fbo = 0, prev_viewport[4];
            glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prev_fbo);
            glGetIntegerv(GL_VIEWPORT, prev_viewport);
            const GLboolean depth_was_on = glIsEnabled(GL_DEPTH_TEST);
            const GLboolean blend_was_on = glIsEnabled(GL_BLEND);
            const GLboolean scissor_was_on = glIsEnabled(GL_SCISSOR_TEST);
            const GLboolean cull_was_on = glIsEnabled(GL_CULL_FACE);

            EnsureFramebuffers(w, h);
            glBindFramebuffer(GL_FRAMEBUFFER, g_msaa_fbo);
            glViewport(0, 0, w, h);
            glDisable(GL_SCISSOR_TEST);
            glDisable(GL_CULL_FACE);
            glClear(GL_DEPTH_BUFFER_BIT);

            const SceneColors sc = Colors();
            const float ground_y = -std::min(g_alt + kGearHeight, kMaxGroundDrop);
            ground_y_out = ground_y;

            // Camera
            const float az = g_cam_az + (g_follow_heading ? g_heading * kPi / 180.0f : 0.0f);
            V3 eye{g_cam_dist * std::cos(g_cam_el) * -std::sin(az), g_cam_dist * std::sin(g_cam_el),
                   g_cam_dist * std::cos(g_cam_el) * std::cos(az)};
            if (g_show_ground) eye.y = std::max(eye.y, ground_y + 0.4f);  // never below the ground
            const bool top = g_cam_el > 1.4f;
            const M4 view = LookAt(eye, {0, 0, 0}, top ? V3{std::sin(az), 0, -std::cos(az)} : V3{0, 1, 0});
            const M4 proj = Perspective(40.0f * kPi / 180.0f, float(w) / float(std::max(h, 1)), 0.1f, 600.0f);
            const M4 vp = proj * view;

            // Sky and distant ground
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);
            glUseProgram(g_sky);
            const M4 inv = Inverse(vp);
            glUniformMatrix4fv(us_inv_vp, 1, GL_FALSE, inv.m);
            glUniform3f(us_eye, eye.x, eye.y, eye.z);
            glUniform3f(us_zenith, sc.zenith.x, sc.zenith.y, sc.zenith.z);
            glUniform3f(us_horizon, sc.horizon.x, sc.horizon.y, sc.horizon.z);
            glUniform3f(us_ground, sc.ground.x, sc.ground.y, sc.ground.z);
            glUniform3f(us_ground_far, sc.ground_far.x, sc.ground_far.y, sc.ground_far.z);
            glBindVertexArray(g_empty_vao);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            glUseProgram(g_program);
            glUniform3f(u_eye, eye.x, eye.y, eye.z);
            glUniform3f(u_fog, sc.ground_far.x, sc.ground_far.y, sc.ground_far.z);
            glUniform2f(u_fog_range, 40.0f, kGridExtent * 0.95f);
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

            if (g_show_ground) {
                // Ground grid, scrolled so the lines move under the airplane as it flies
                // (north is -Z, east is +X; the grid moves the opposite way).
                const float ox = -std::fmod(g_east_m, kGridMajor), oz = std::fmod(g_north_m, kGridMajor);
                const M4 grid = Translate({ox, ground_y, oz});
                glDepthMask(GL_FALSE);
                const float minor[4] = {sc.grid_minor.x, sc.grid_minor.y, sc.grid_minor.z, 0.55f};
                SetObject(vp, grid, 0.0f, minor);
                g_grid_minor.Draw(GL_LINES);
                const float major[4] = {sc.grid_major.x, sc.grid_major.y, sc.grid_major.z, 0.9f};
                SetObject(vp, grid, 0.0f, major);
                g_grid_major.Draw(GL_LINES);

                // Shadow: the airplane flattened onto the ground (sun almost overhead), fading with height
                M4 flat = M4::Identity();
                flat.m[5] = 0.0f;
                const M4 shadow = Translate({0.25f, ground_y + 0.02f, 0.15f}) * flat * Attitude(g_roll, g_pitch, g_heading);
                const float sh_alpha = 0.45f * std::clamp(1.0f - (-ground_y) / 60.0f, 0.15f, 1.0f);
                const float shadow_col[4] = {0.0f, 0.0f, 0.0f, sh_alpha};
                glDisable(GL_DEPTH_TEST);
                // Stencil-free: overlapping triangles would darken twice, so draw into depth once first.
                SetObject(vp, shadow, 0.0f, shadow_col);
                glEnable(GL_DEPTH_TEST);
                glDepthMask(GL_TRUE);
                glDepthFunc(GL_LESS);
                g_airplane.Draw(GL_TRIANGLES);
                glDepthMask(GL_FALSE);

                // Altitude line from the airplane down to the ground
                if (g_alt > 1.0f) {
                    const Theme::Palette& p = Theme::P();
                    const float col[4] = {p.accent.x, p.accent.y, p.accent.z, 0.7f};
                    M4 line = Translate({0, ground_y, 0});
                    line.m[5] = -ground_y;  // scale Y
                    SetObject(vp, line, 0.0f, col);
                    g_line.Draw(GL_LINES);
                }
                glDepthMask(GL_TRUE);
                glClear(GL_DEPTH_BUFFER_BIT);  // the airplane is always above its ground items
            }

            // Airplane
            glDisable(GL_BLEND);
            glEnable(GL_DEPTH_TEST);
            const M4 model = Attitude(g_roll, g_pitch, g_heading);
            SetObject(vp, model, 1.0f, nullptr);
            g_airplane.Draw(GL_TRIANGLES);

            if (g_builtin_model) {
                const M4 hub = model * Translate({0, 0, -2.25f});
                SetObject(vp, hub * RotZ(g_prop_angle), 1.0f, nullptr);
                g_prop.Draw(GL_TRIANGLES);
                if (g_prop_speed > 4.0f) {  // blur disc when spinning fast
                    glEnable(GL_BLEND);
                    glDepthMask(GL_FALSE);
                    const float a = std::min(0.22f, (g_prop_speed - 4.0f) * 0.02f);
                    const float disc[4] = {0.6f, 0.62f, 0.66f, a};
                    SetObject(vp, hub, 0.0f, disc);
                    g_disc.Draw(GL_TRIANGLES);
                    glDepthMask(GL_TRUE);
                    glDisable(GL_BLEND);
                }
            }
            glBindVertexArray(0);
            glUseProgram(0);

            // Resolve MSAA into the texture
            glBindFramebuffer(GL_READ_FRAMEBUFFER, g_msaa_fbo);
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, g_fbo);
            glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);

            // Restore what ImGui's renderer and main() expect
            glBindFramebuffer(GL_FRAMEBUFFER, GLuint(prev_fbo));
            glViewport(prev_viewport[0], prev_viewport[1], prev_viewport[2], prev_viewport[3]);
            if (!depth_was_on) glDisable(GL_DEPTH_TEST); else glEnable(GL_DEPTH_TEST);
            if (blend_was_on) glEnable(GL_BLEND); else glDisable(GL_BLEND);
            if (scissor_was_on) glEnable(GL_SCISSOR_TEST);
            if (cull_was_on) glEnable(GL_CULL_FACE);
            return vp;
        }

        bool Project(const M4& vp, V3 p, ImVec2 origin, ImVec2 size, ImVec2& out)
        {
            const float x = vp.m[0] * p.x + vp.m[4] * p.y + vp.m[8] * p.z + vp.m[12];
            const float y = vp.m[1] * p.x + vp.m[5] * p.y + vp.m[9] * p.z + vp.m[13];
            const float wc = vp.m[3] * p.x + vp.m[7] * p.y + vp.m[11] * p.z + vp.m[15];
            if (wc <= 0.1f) return false;  // behind the camera
            out = ImVec2(origin.x + (x / wc * 0.5f + 0.5f) * size.x, origin.y + (0.5f - y / wc * 0.5f) * size.y);
            return out.x >= origin.x && out.y >= origin.y && out.x <= origin.x + size.x && out.y <= origin.y + size.y;
        }

        // Compass letters on the ground around the airplane.
        void CompassLabels(const M4& vp, float ground_y, ImVec2 origin, ImVec2 size)
        {
            if (!g_show_ground) return;
            const float r = 45.0f;
            struct { const char* t; V3 p; } marks[] = {
                {"N", {0, ground_y, -r}}, {"E", {r, ground_y, 0}}, {"S", {0, ground_y, r}}, {"W", {-r, ground_y, 0}},
            };
            ImDrawList* dl = ImGui::GetWindowDrawList();
            Theme::FontScope f(Theme::Font::Medium);
            for (const auto& mk : marks) {
                ImVec2 s;
                if (!Project(vp, mk.p, origin, size, s)) continue;
                const ImVec2 ts = ImGui::CalcTextSize(mk.t);
                const ImVec4 col = mk.t[0] == 'N' ? Theme::P().bad : Theme::P().text;
                dl->AddText(ImVec2(s.x - ts.x * 0.5f, s.y - ts.y * 0.5f), Theme::Col(col, 0.85f), mk.t);
            }
        }

        // Text panel in the top-left corner.
        void Readout(ImVec2 origin)
        {
            Theme::FontScope f(Theme::Font::Small);
            const float pad = 8.0f * Theme::Scale();
            char lines[4][48];
            std::snprintf(lines[0], sizeof(lines[0]), "Roll   %+6.1f\xC2\xB0", g_roll);
            std::snprintf(lines[1], sizeof(lines[1]), "Pitch  %+6.1f\xC2\xB0", g_pitch);
            std::snprintf(lines[2], sizeof(lines[2]), "Hdg    %05.1f\xC2\xB0", g_heading);
            std::snprintf(lines[3], sizeof(lines[3]), "Alt    %6.1f m", g_alt);
            float wmax = 0.0f;
            for (const auto& l : lines) wmax = std::max(wmax, ImGui::CalcTextSize(l).x);
            const float lh = ImGui::GetTextLineHeight();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 a(origin.x + pad, origin.y + pad);
            const ImVec2 b(a.x + wmax + pad * 1.5f, a.y + lh * 4 + pad * 1.2f);
            dl->AddRectFilled(a, b, Theme::Col(Theme::P().bg, 0.55f), 6.0f * Theme::Scale());
            for (int i = 0; i < 4; ++i)
                dl->AddText(ImVec2(a.x + pad * 0.75f, a.y + pad * 0.6f + lh * float(i)), Theme::Col(Theme::P().text, 0.92f), lines[i]);
        }

        // Camera preset buttons in the top-right corner. Returns true if the mouse is over them.
        bool PresetButtons(ImVec2 origin, ImVec2 size)
        {
            const float pad = 8.0f * Theme::Scale();
            Theme::FontScope f(Theme::Font::Small);
            const ImGuiStyle& st = ImGui::GetStyle();
            float total = 0.0f;
            for (const auto& p : kPresets) total += ImGui::CalcTextSize(p.name).x + st.FramePadding.x * 2.0f + 4.0f;
            ImGui::SetCursorScreenPos(ImVec2(origin.x + size.x - total - pad, origin.y + pad));
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(4.0f, 4.0f));
            ImGui::PushStyleColor(ImGuiCol_Button, Theme::P().bg);
            bool hovered = false;
            for (const auto& p : kPresets) {
                const bool active = std::fabs(std::remainder(g_target_az - p.az, 2.0f * kPi)) < 0.01f
                                 && std::fabs(g_target_el - p.el) < 0.01f;
                if (active) ImGui::PushStyleColor(ImGuiCol_Button, Theme::P().accent);
                if (ImGui::SmallButton(p.name)) {
                    g_target_az = p.az; g_target_el = p.el; g_target_dist = p.dist;
                }
                if (active) ImGui::PopStyleColor();
                hovered |= ImGui::IsItemHovered();
                ImGui::SameLine();
            }
            ImGui::NewLine();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar();
            return hovered;
        }
    }

    void ShowWindow(bool* p_open)
    {
        if (!*p_open)
            return;

        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        const bool open = ImGui::Begin(kWindowTitle, p_open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PopStyleVar();
        if (!open) {
            ImGui::End();
            return;
        }

        if (!g_init_done) {
            g_init_done = true;
            g_init_failed = !Init();
        }

        const ImVec2 origin = ImGui::GetCursorScreenPos();
        const ImVec2 size = ImGui::GetContentRegionAvail();
        if (g_init_failed || size.x < 8.0f || size.y < 8.0f) {
            ImGui::TextDisabled("%s", g_init_failed ? "3D view unavailable (see Terminal)" : "");
            ImGui::End();
            return;
        }

        UpdateState();
        const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
        const int w = std::max(1, int(size.x * scale.x)), h = std::max(1, int(size.y * scale.y));
        float ground_y = 0.0f;
        const M4 vp = RenderScene(w, h, ground_y);

        // The scene, plus an invisible button over it that takes the mouse (orbit / zoom / menu).
        // The texture is bottom-up (OpenGL), so V is flipped.
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddImage((ImTextureID)(intptr_t)g_tex, origin, ImVec2(origin.x + size.x, origin.y + size.y), ImVec2(0, 1), ImVec2(1, 0));
        ImGui::InvisibleButton("##3d_canvas", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        ImGui::SetItemAllowOverlap();
        const bool canvas_hovered = ImGui::IsItemHovered();
        const bool canvas_active = ImGui::IsItemActive();

        const ImGuiIO& io = ImGui::GetIO();
        if (canvas_hovered) {
            if (io.MouseWheel != 0.0f)
                g_target_dist = std::clamp(g_target_dist * std::pow(0.88f, io.MouseWheel), 4.0f, 150.0f);
            if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                g_target_az = kPresets[0].az; g_target_el = kPresets[0].el; g_target_dist = kPresets[0].dist;
            }
        }
        if (canvas_active && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f)) {
            g_target_az -= io.MouseDelta.x * 0.01f;
            g_target_el = std::clamp(g_target_el + io.MouseDelta.y * 0.01f, -0.6f, 1.45f);
            g_cam_az = g_target_az;  // direct while dragging
            g_cam_el = g_target_el;
        }
        if (ImGui::BeginPopupContextItem("##3d_menu")) {
            ImGui::MenuItem("Camera follows heading", nullptr, &g_follow_heading);
            ImGui::MenuItem("Show ground", nullptr, &g_show_ground);
            if (ImGui::MenuItem("Reset view")) {
                g_target_az = kPresets[0].az; g_target_el = kPresets[0].el; g_target_dist = kPresets[0].dist;
            }
            ImGui::Separator();
            ImGui::TextDisabled("Model: %s", g_model_name.c_str());
            ImGui::EndPopup();
        }

        CompassLabels(vp, ground_y, origin, size);
        Readout(origin);
        if (size.x > 300.0f * Theme::Scale())
            PresetButtons(origin, size);

        ImGui::End();
    }

    void Shutdown()
    {
        FreeFramebuffers();
        for (GpuMesh* m : {&g_airplane, &g_prop, &g_disc, &g_grid_minor, &g_grid_major, &g_line}) m->Free();
        if (g_empty_vao) glDeleteVertexArrays(1, &g_empty_vao);
        if (g_program) glDeleteProgram(g_program);
        if (g_sky) glDeleteProgram(g_sky);
        g_empty_vao = g_program = g_sky = 0;
        g_init_done = false;
    }
}
