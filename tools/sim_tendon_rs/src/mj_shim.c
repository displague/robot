#include <mujoco/mujoco.h>
#include <string.h>

mjModel* shim_load_xml(const char* path, char* err, int err_sz) {
    return mj_loadXML(path, NULL, err, err_sz);
}

mjData* shim_make_data(const mjModel* m) { return mj_makeData(m); }
void shim_delete_data(mjData* d) { mj_deleteData(d); }
void shim_delete_model(mjModel* m) { mj_deleteModel(m); }
void shim_reset_data(const mjModel* m, mjData* d) { mj_resetData(m, d); }
void shim_forward(const mjModel* m, mjData* d) { mj_forward(m, d); }
void shim_step(const mjModel* m, mjData* d) { mj_step(m, d); }
void shim_kinematics(const mjModel* m, mjData* d) { mj_kinematics(m, d); }
int shim_name2id(const mjModel* m, int type, const char* name) { return mj_name2id(m, type, name); }
const char* shim_id2name(const mjModel* m, int type, int id) { return mj_id2name(m, type, id); }
void shim_contact_force(const mjModel* m, const mjData* d, int id, double* f6) {
    mj_contactForce(m, d, id, f6);
}

double shim_opt_timestep(const mjModel* m) { return m->opt.timestep; }
void shim_set_noslip(mjModel* m, int iters) { m->opt.noslip_iterations = iters; }
void shim_set_floor_mu(mjModel* m, double mu) {
    for (int i = 0; i < m->ngeom; i++) {
        m->geom_friction[3 * i] = mu;
    }
}

int shim_nbody(const mjModel* m) { return m->nbody; }
int shim_nq(const mjModel* m) { return m->nq; }
int shim_nv(const mjModel* m) { return m->nv; }
int shim_nu(const mjModel* m) { return m->nu; }
int shim_ntendon(const mjModel* m) { return m->ntendon; }
int shim_ncon(const mjData* d) { return d->ncon; }
double shim_time(const mjData* d) { return d->time; }
double* shim_qpos(mjData* d) { return d->qpos; }
double* shim_ctrl(mjData* d) { return d->ctrl; }
double* shim_xpos(mjData* d) { return d->xpos; }
double* shim_xmat(mjData* d) { return d->xmat; }
double* shim_subtree_com(mjData* d) { return d->subtree_com; }
