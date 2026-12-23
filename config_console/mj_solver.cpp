// Persistent MuJoCo 4.0.1 closed-chain kinematics solver for config_console.
// Speaks simple tab-separated commands on stdin and JSON lines on stdout.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

std::string json_escape(const std::string& input) {
  std::string out;
  out.reserve(input.size() + 4);
  for (unsigned char c : input) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));
        }
    }
  }
  return out;
}

std::string safe_name(const mjModel* m, mjtObj type, int id) {
  const char* name = mj_id2name(m, type, id);
  return name ? std::string(name) : std::string();
}

const char* joint_type_name(int type) {
  switch (type) {
    case mjJNT_FREE: return "free";
    case mjJNT_BALL: return "ball";
    case mjJNT_SLIDE: return "slide";
    case mjJNT_HINGE: return "hinge";
    default: return "unknown";
  }
}

const char* eq_type_name(int type) {
  switch (type) {
    case mjEQ_CONNECT: return "connect";
    case mjEQ_WELD: return "weld";
    case mjEQ_JOINT: return "joint";
    case mjEQ_TENDON: return "tendon";
    case mjEQ_FLEX: return "flex";
    default: return "other";
  }
}

void write_vec(std::ostringstream& out, const mjtNum* v, int n) {
  out << '[';
  for (int i = 0; i < n; ++i) {
    if (i) out << ',';
    double val = std::isfinite(v[i]) ? static_cast<double>(v[i]) : 0.0;
    out << val;
  }
  out << ']';
}

bool solve_linear(int n, std::vector<double>& a, std::vector<double>& b, std::vector<double>& x) {
  // Gaussian elimination with partial pivoting for small dense systems.
  x.assign(n, 0.0);
  for (int col = 0; col < n; ++col) {
    int pivot = col;
    double best = std::abs(a[col * n + col]);
    for (int row = col + 1; row < n; ++row) {
      double mag = std::abs(a[row * n + col]);
      if (mag > best) {
        best = mag;
        pivot = row;
      }
    }
    if (best < 1e-18 || !std::isfinite(best)) {
      return false;
    }
    if (pivot != col) {
      for (int k = col; k < n; ++k) {
        std::swap(a[col * n + k], a[pivot * n + k]);
      }
      std::swap(b[col], b[pivot]);
    }
    double diag = a[col * n + col];
    for (int row = col + 1; row < n; ++row) {
      double factor = a[row * n + col] / diag;
      if (factor == 0.0) continue;
      for (int k = col + 1; k < n; ++k) {
        a[row * n + k] -= factor * a[col * n + k];
      }
      b[row] -= factor * b[col];
    }
  }
  for (int row = n - 1; row >= 0; --row) {
    double sum = b[row];
    for (int k = row + 1; k < n; ++k) {
      sum -= a[row * n + k] * x[k];
    }
    double val = sum / a[row * n + row];
    if (!std::isfinite(val)) return false;
    x[row] = val;
  }
  return true;
}

struct SolverState {
  mjModel* m = nullptr;
  mjData* d = nullptr;
  std::vector<mjtNum> last_qpos;
  std::string loaded_path;

  ~SolverState() { unload(); }

  void unload() {
    if (d) { mj_deleteData(d); d = nullptr; }
    if (m) { mj_deleteModel(m); m = nullptr; }
    last_qpos.clear();
    loaded_path.clear();
  }

  std::string emit_pose(bool converged, double max_err, int iterations,
                        const std::vector<double>& eq_errors, const std::string& note) {
    std::ostringstream out;
    out << std::setprecision(10);
    out << "{\"ok\":true";
    out << ",\"converged\":" << (converged ? "true" : "false");
    out << ",\"maxError\":" << max_err;
    out << ",\"iterations\":" << iterations;
    out << ",\"neq\":" << m->neq;
    if (!note.empty()) {
      out << ",\"note\":\"" << json_escape(note) << "\"";
    }
    out << ",\"eqErrors\":[";
    for (size_t i = 0; i < eq_errors.size(); ++i) {
      if (i) out << ',';
      out << eq_errors[i];
    }
    out << "],\"bodies\":{";
    bool first = true;
    for (int b = 0; b < m->nbody; ++b) {
      std::string name = safe_name(m, mjOBJ_BODY, b);
      if (b == 0 && name.empty()) name = "world";
      if (name.empty()) continue;
      if (!first) out << ',';
      first = false;
      out << "\"" << json_escape(name) << "\":{\"pos\":";
      write_vec(out, d->xpos + 3 * b, 3);
      out << ",\"quat\":";
      write_vec(out, d->xquat + 4 * b, 4);
      out << '}';
    }
    out << "},\"joints\":{";
    first = true;
    for (int j = 0; j < m->njnt; ++j) {
      std::string name = safe_name(m, mjOBJ_JOINT, j);
      if (name.empty()) continue;
      if (!first) out << ',';
      first = false;
      int qadr = m->jnt_qposadr[j];
      out << "\"" << json_escape(name) << "\":{\"type\":\"" << joint_type_name(m->jnt_type[j]) << "\"";
      out << ",\"body\":\"" << json_escape(safe_name(m, mjOBJ_BODY, m->jnt_bodyid[j])) << "\"";
      out << ",\"anchor\":";
      write_vec(out, d->xanchor + 3 * j, 3);
      out << ",\"axis\":";
      write_vec(out, d->xaxis + 3 * j, 3);
      if (m->jnt_type[j] == mjJNT_HINGE || m->jnt_type[j] == mjJNT_SLIDE) {
        out << ",\"qpos\":" << static_cast<double>(d->qpos[qadr]);
        out << ",\"qpos0\":" << static_cast<double>(m->qpos0[qadr]);
        out << ",\"deltaFromCad\":" << static_cast<double>(d->qpos[qadr] - m->qpos0[qadr]);
      }
      out << '}';
    }
    out << "},\"sites\":{";
    first = true;
    for (int s = 0; s < m->nsite; ++s) {
      std::string name = safe_name(m, mjOBJ_SITE, s);
      if (name.empty()) continue;
      if (!first) out << ',';
      first = false;
      mjtNum sq[4];
      mju_mat2Quat(sq, d->site_xmat + 9 * s);
      out << "\"" << json_escape(name) << "\":{\"pos\":";
      write_vec(out, d->site_xpos + 3 * s, 3);
      out << ",\"quat\":";
      write_vec(out, sq, 4);
      out << '}';
    }
    out << "}}";
    return out.str();
  }

  int active_eq_rows() const {
    int rows = 0;
    for (int e = 0; e < m->neq; ++e) {
      if (!m->eq_active0[e]) continue;
      if (m->eq_type[e] == mjEQ_CONNECT) rows += 3;
      else if (m->eq_type[e] == mjEQ_WELD) rows += 6;
      else if (m->eq_type[e] == mjEQ_JOINT) rows += 1;
    }
    return rows;
  }

  void eval_constraints(std::vector<double>& r, std::vector<double>* J,
                        std::vector<double>& eq_errors, double& max_err) {
    mj_kinematics(m, d);
    mj_comPos(m, d);
    r.clear();
    eq_errors.clear();
    max_err = 0.0;
    int nv = m->nv;
    if (J) J->clear();

    std::vector<mjtNum> jp1(3 * nv), jr1(3 * nv), jp2(3 * nv), jr2(3 * nv);
    for (int e = 0; e < m->neq; ++e) {
      if (!m->eq_active0[e]) {
        eq_errors.push_back(0.0);
        continue;
      }
      int type = m->eq_type[e];
      int objtype = m->eq_objtype[e];
      int id1 = m->eq_obj1id[e];
      int id2 = m->eq_obj2id[e];
      const mjtNum* data = m->eq_data + mjNEQDATA * e;

      if (type == mjEQ_CONNECT) {
        mjtNum p1[3], p2[3];
        if (objtype == mjOBJ_SITE) {
          mju_copy3(p1, d->site_xpos + 3 * id1);
          mju_copy3(p2, d->site_xpos + 3 * id2);
          if (J) {
            mj_jacSite(m, d, jp1.data(), nullptr, id1);
            mj_jacSite(m, d, jp2.data(), nullptr, id2);
          }
        } else {
          // Body anchor 1 transformed by body 1, anchor 2 transformed by body 2
          // (MuJoCo stores local anchors in eq_data[0..2] and eq_data[3..5]).
          mjtNum w1[3], w2[3];
          mju_rotVecQuat(w1, data, d->xquat + 4 * id1);
          mju_add3(p1, d->xpos + 3 * id1, w1);
          mju_rotVecQuat(w2, data + 3, d->xquat + 4 * id2);
          mju_add3(p2, d->xpos + 3 * id2, w2);
          if (J) {
            mj_jac(m, d, jp1.data(), nullptr, p1, id1);
            mj_jac(m, d, jp2.data(), nullptr, p2, id2);
          }
        }
        double err_norm = 0.0;
        for (int k = 0; k < 3; ++k) {
          double diff = static_cast<double>(p1[k] - p2[k]);
          r.push_back(diff);
          err_norm += diff * diff;
          if (J) {
            for (int c = 0; c < nv; ++c) {
              J->push_back(static_cast<double>(jp1[k * nv + c] - jp2[k * nv + c]));
            }
          }
        }
        err_norm = std::sqrt(err_norm);
        eq_errors.push_back(err_norm);
        max_err = std::max(max_err, err_norm);
      } else if (type == mjEQ_WELD) {
        mjtNum p1[3], p2[3], q1[4], q2[4], dq[3];
        if (objtype == mjOBJ_SITE) {
          mju_copy3(p1, d->site_xpos + 3 * id1);
          mju_copy3(p2, d->site_xpos + 3 * id2);
          mju_mat2Quat(q1, d->site_xmat + 9 * id1);
          mju_mat2Quat(q2, d->site_xmat + 9 * id2);
          if (J) {
            mj_jacSite(m, d, jp1.data(), jr1.data(), id1);
            mj_jacSite(m, d, jp2.data(), jr2.data(), id2);
          }
        } else {
          mjtNum w1[3], w2[3];
          mju_rotVecQuat(w1, data, d->xquat + 4 * id1);
          mju_add3(p1, d->xpos + 3 * id1, w1);
          mju_rotVecQuat(w2, data + 3, d->xquat + 4 * id2);
          mju_add3(p2, d->xpos + 3 * id2, w2);
          mju_copy4(q1, d->xquat + 4 * id1);
          mju_mulQuat(q2, d->xquat + 4 * id2, data + 6);
          if (J) {
            mj_jac(m, d, jp1.data(), jr1.data(), p1, id1);
            mj_jac(m, d, jp2.data(), jr2.data(), p2, id2);
          }
        }
        mju_subQuat(dq, q1, q2);
        double pos_err = 0.0;
        for (int k = 0; k < 3; ++k) {
          double diff = static_cast<double>(p1[k] - p2[k]);
          r.push_back(diff);
          pos_err += diff * diff;
          if (J) {
            for (int c = 0; c < nv; ++c) {
              J->push_back(static_cast<double>(jp1[k * nv + c] - jp2[k * nv + c]));
            }
          }
        }
        for (int k = 0; k < 3; ++k) {
          double diff = static_cast<double>(dq[k]);
          r.push_back(diff);
          if (J) {
            for (int c = 0; c < nv; ++c) {
              J->push_back(static_cast<double>(jr1[k * nv + c] - jr2[k * nv + c]));
            }
          }
        }
        pos_err = std::sqrt(pos_err);
        double rot_err = mju_norm3(dq);
        eq_errors.push_back(std::max(pos_err, rot_err));
        max_err = std::max(max_err, std::max(pos_err, rot_err));
      } else if (type == mjEQ_JOINT) {
        int qadr1 = m->jnt_qposadr[id1];
        int dadr1 = m->jnt_dofadr[id1];
        double y = static_cast<double>(d->qpos[qadr1] - m->qpos0[qadr1]);
        double x = (id2 >= 0) ? static_cast<double>(d->qpos[m->jnt_qposadr[id2]] - m->qpos0[m->jnt_qposadr[id2]]) : 0.0;
        double poly = data[0] + data[1] * x + data[2] * x * x + data[3] * x * x * x + data[4] * x * x * x * x;
        double dpoly = data[1] + 2 * data[2] * x + 3 * data[3] * x * x + 4 * data[4] * x * x * x;
        double diff = y - poly;
        r.push_back(diff);
        if (J) {
          int start = static_cast<int>(J->size());
          J->resize(start + nv, 0.0);
          (*J)[start + dadr1] = 1.0;
          if (id2 >= 0) {
            (*J)[start + m->jnt_dofadr[id2]] = -dpoly;
          }
        }
        double err = std::abs(diff);
        eq_errors.push_back(err);
        max_err = std::max(max_err, err);
      } else {
        eq_errors.push_back(0.0);
      }
    }
  }

  std::string cmd_load(const std::string& path) {
    char error[1024] = {0};
    mjModel* next_m = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    if (!next_m) {
      std::ostringstream out;
      out << "{\"ok\":false,\"error\":\"" << json_escape(error[0] ? error : "mj_loadXML failed") << "\"}";
      return out.str();
    }
    mjData* next_d = mj_makeData(next_m);
    if (!next_d) {
      mj_deleteModel(next_m);
      return "{\"ok\":false,\"error\":\"mj_makeData failed\"}";
    }
    unload();
    m = next_m;
    d = next_d;
    loaded_path = path;
    mj_resetData(m, d);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    last_qpos.assign(d->qpos, d->qpos + m->nq);

    std::vector<double> r, eq_errors;
    double max_err = 0.0;
    eval_constraints(r, nullptr, eq_errors, max_err);

    std::ostringstream out;
    out << std::setprecision(10);
    out << "{\"ok\":true,\"nq\":" << m->nq << ",\"nv\":" << m->nv
        << ",\"nbody\":" << m->nbody << ",\"njnt\":" << m->njnt
        << ",\"nsite\":" << m->nsite << ",\"neq\":" << m->neq
        << ",\"eqTypes\":[";
    for (int e = 0; e < m->neq; ++e) {
      if (e) out << ',';
      out << "{\"type\":\"" << eq_type_name(m->eq_type[e]) << "\",\"active\":"
          << (m->eq_active0[e] ? "true" : "false") << "}";
    }
    out << "],\"pose\":" << emit_pose(true, max_err, 0, eq_errors, "") << '}';
    return out.str();
  }

  std::string cmd_solve(const std::unordered_map<std::string, double>& qpos_targets,
                        const std::unordered_set<std::string>& pinned_joints,
                        bool solve_eq, bool warm_start) {
    if (!m || !d) return "{\"ok\":false,\"error\":\"no model loaded\"}";

    std::unordered_set<int> fixed_dofs;
    for (int j = 0; j < m->njnt; ++j) {
      int t = m->jnt_type[j];
      int dadr = m->jnt_dofadr[j];
      if (t == mjJNT_FREE) {
        for (int k = 0; k < 6; ++k) fixed_dofs.insert(dadr + k);
      } else if (t == mjJNT_HINGE || t == mjJNT_SLIDE) {
        std::string name = safe_name(m, mjOBJ_JOINT, j);
        if (pinned_joints.count(name) || qpos_targets.count(name)) {
          fixed_dofs.insert(dadr);
        }
      }
    }

    std::vector<int> free_dofs;
    for (int j = 0; j < m->njnt; ++j) {
      int t = m->jnt_type[j];
      int dadr = m->jnt_dofadr[j];
      int dof_count = (t == mjJNT_FREE) ? 6 : (t == mjJNT_BALL) ? 3 : 1;
      for (int k = 0; k < dof_count; ++k) {
        if (!fixed_dofs.count(dadr + k)) {
          free_dofs.push_back(dadr + k);
        }
      }
    }

    auto run_attempt = [&](const std::vector<mjtNum>& seed,
                           std::vector<mjtNum>& best_qpos,
                           std::vector<double>& best_eq_errors,
                           double& best_max_err,
                           int& total_iters) -> bool {
      std::copy(seed.begin(), seed.end(), d->qpos);
      // Apply pinned targets cleanly on top of the seed.
      for (int j = 0; j < m->njnt; ++j) {
        int t = m->jnt_type[j];
        int qadr = m->jnt_qposadr[j];
        if (t == mjJNT_FREE) {
          for (int k = 0; k < 7; ++k) d->qpos[qadr + k] = m->qpos0[qadr + k];
        } else if (t == mjJNT_HINGE || t == mjJNT_SLIDE) {
          std::string name = safe_name(m, mjOBJ_JOINT, j);
          auto it = qpos_targets.find(name);
          if (it != qpos_targets.end()) {
            d->qpos[qadr] = static_cast<mjtNum>(it->second);
          } else if (pinned_joints.count(name)) {
            d->qpos[qadr] = m->qpos0[qadr];
          }
        }
      }
      mj_normalizeQuat(m, d->qpos);

      std::vector<double> r, J, eq_errors;
      double max_err = 0.0;
      eval_constraints(r, nullptr, eq_errors, max_err);
      best_qpos.assign(d->qpos, d->qpos + m->nq);
      best_eq_errors = eq_errors;
      best_max_err = max_err;
      total_iters = 0;

      if (!solve_eq || r.empty() || free_dofs.empty() || max_err < 1e-9) {
        return max_err < 1e-4;
      }

      double cost = 0.0;
      for (double v : r) cost += v * v;
      cost *= 0.5;

      int nf = static_cast<int>(free_dofs.size());
      int nv = m->nv;
      double lambda = 1e-6;
      std::vector<mjtNum> q_save(m->nq), q_trial(m->nq), qvel(nv, 0.0);
      std::vector<double> H(nf * nf), g(nf), step(nf), r_trial, eq_trial;

      const int max_iters = 80;
      for (int iter = 0; iter < max_iters; ++iter) {
        total_iters = iter + 1;
        eval_constraints(r, &J, eq_errors, max_err);
        if (max_err < 1e-9) {
          best_qpos.assign(d->qpos, d->qpos + m->nq);
          best_eq_errors = eq_errors;
          best_max_err = max_err;
          return true;
        }
        int mr = static_cast<int>(r.size());
        std::fill(H.begin(), H.end(), 0.0);
        std::fill(g.begin(), g.end(), 0.0);
        for (int row = 0; row < mr; ++row) {
          const double* jrow = J.data() + row * nv;
          double rv = r[row];
          for (int i = 0; i < nf; ++i) {
            double ji = jrow[free_dofs[i]];
            if (ji == 0.0) continue;
            g[i] -= ji * rv;
            for (int k = i; k < nf; ++k) {
              H[i * nf + k] += ji * jrow[free_dofs[k]];
            }
          }
        }
        for (int i = 0; i < nf; ++i) {
          for (int k = 0; k < i; ++k) H[i * nf + k] = H[k * nf + i];
          H[i * nf + i] += lambda;
        }
        std::vector<double> Hc = H, gc = g;
        if (!solve_linear(nf, Hc, gc, step)) {
          lambda *= 10.0;
          if (lambda > 1e8) break;
          continue;
        }
        double step_norm = 0.0;
        for (double s : step) step_norm = std::max(step_norm, std::abs(s));
        // Clamp extreme step sizes per iteration to stay in the right branch.
        double scale = (step_norm > 0.35) ? (0.35 / step_norm) : 1.0;

        std::copy(d->qpos, d->qpos + m->nq, q_save.begin());
        std::copy(d->qpos, d->qpos + m->nq, q_trial.begin());
        std::fill(qvel.begin(), qvel.end(), 0.0);
        for (int i = 0; i < nf; ++i) {
          qvel[free_dofs[i]] = static_cast<mjtNum>(step[i] * scale);
        }
        mj_integratePos(m, q_trial.data(), qvel.data(), 1.0);
        mj_normalizeQuat(m, q_trial.data());
        std::copy(q_trial.begin(), q_trial.end(), d->qpos);

        double trial_max = 0.0;
        eval_constraints(r_trial, nullptr, eq_trial, trial_max);
        double trial_cost = 0.0;
        for (double v : r_trial) trial_cost += v * v;
        trial_cost *= 0.5;

        if (std::isfinite(trial_cost) && trial_cost < cost) {
          cost = trial_cost;
          best_qpos.assign(d->qpos, d->qpos + m->nq);
          best_eq_errors = eq_trial;
          best_max_err = trial_max;
          lambda = std::max(1e-12, lambda * 0.25);
          if (trial_max < 1e-9 || (step_norm * scale < 1e-10 && trial_max < 1e-5)) {
            break;
          }
        } else {
          std::copy(q_save.begin(), q_save.end(), d->qpos);
          lambda *= 5.0;
          if (lambda > 1e8) break;
        }
      }
      std::copy(best_qpos.begin(), best_qpos.end(), d->qpos);
      mj_kinematics(m, d);
      mj_comPos(m, d);
      return best_max_err < 1e-4;
    };

    std::vector<mjtNum> cad_seed(m->qpos0, m->qpos0 + m->nq);
    std::vector<mjtNum> best_qpos;
    std::vector<double> best_eq_errors;
    double best_max_err = 0.0;
    int iters = 0;

    bool ok = run_attempt(warm_start && last_qpos.size() == static_cast<size_t>(m->nq) ? last_qpos : cad_seed,
                          best_qpos, best_eq_errors, best_max_err, iters);
    if (!ok && warm_start && solve_eq) {
      std::vector<mjtNum> retry_qpos;
      std::vector<double> retry_errors;
      double retry_err = 0.0;
      int retry_iters = 0;
      bool retry_ok = run_attempt(cad_seed, retry_qpos, retry_errors, retry_err, retry_iters);
      if (retry_err < best_max_err) {
        best_qpos = std::move(retry_qpos);
        best_eq_errors = std::move(retry_errors);
        best_max_err = retry_err;
        iters = retry_iters;
        ok = retry_ok;
      }
    }

    std::copy(best_qpos.begin(), best_qpos.end(), d->qpos);
    mj_kinematics(m, d);
    mj_comPos(m, d);
    if (ok || !solve_eq) {
      last_qpos = best_qpos;
    }

    std::string note;
    if (!solve_eq && m->neq > 0) note = "equality_disabled";
    else if (!ok) note = "equality_not_converged";
    return emit_pose(ok, best_max_err, iters, best_eq_errors, note);
  }
};

std::vector<std::string> split_tabs(const std::string& line) {
  std::vector<std::string> parts;
  size_t start = 0;
  while (true) {
    size_t pos = line.find('\t', start);
    if (pos == std::string::npos) {
      parts.push_back(line.substr(start));
      break;
    }
    parts.push_back(line.substr(start, pos - start));
    start = pos + 1;
  }
  return parts;
}

}  // namespace

int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  SolverState state;
  std::string line;
  while (std::getline(std::cin, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    auto parts = split_tabs(line);
    const auto& cmd = parts[0];
    try {
      if (cmd == "PING") {
        std::cout << "{\"ok\":true,\"version\":\"" << json_escape(mj_versionString()) << "\"}\n" << std::flush;
      } else if (cmd == "LOAD" && parts.size() >= 2) {
        std::cout << state.cmd_load(parts[1]) << '\n' << std::flush;
      } else if (cmd == "SOLVE" && parts.size() >= 4) {
        bool solve_eq = (parts[1] == "1");
        bool warm_start = (parts[2] == "1");
        int count = std::stoi(parts[3]);
        int pin_count = (parts.size() >= 5) ? std::stoi(parts[4]) : 0;
        std::unordered_map<std::string, double> targets;
        std::unordered_set<std::string> pinned;
        for (int i = 0; i < count; ++i) {
          if (!std::getline(std::cin, line)) break;
          if (!line.empty() && line.back() == '\r') line.pop_back();
          auto kv = split_tabs(line);
          if (kv.size() >= 2) {
            targets[kv[0]] = std::stod(kv[1]);
          }
        }
        for (int i = 0; i < pin_count; ++i) {
          if (!std::getline(std::cin, line)) break;
          if (!line.empty() && line.back() == '\r') line.pop_back();
          if (!line.empty()) pinned.insert(line);
        }
        std::cout << state.cmd_solve(targets, pinned, solve_eq, warm_start) << '\n' << std::flush;
      } else if (cmd == "QUIT") {
        break;
      } else {
        std::cout << "{\"ok\":false,\"error\":\"invalid command\"}\n" << std::flush;
      }
    } catch (const std::exception& e) {
      std::cout << "{\"ok\":false,\"error\":\"" << json_escape(e.what()) << "\"}\n" << std::flush;
    }
  }
  return 0;
}
