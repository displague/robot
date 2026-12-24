#include <mujoco/mujoco.h>
#include <string.h>

mjModel* shim_load_xml(const char* path, char* err, int err_sz) {
    return mj_loadXML(path, NULL, err, err_sz);
}

mjModel* shim_load_xml_string(const char* xml, int len, char* err, int err_sz) {
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    mj_addBufferVFS(&vfs, "model.xml", xml, len);
    mjModel* m = mj_loadXML("model.xml", &vfs, err, err_sz);
    mj_deleteVFS(&vfs);
    return m;
}

mjData* shim_make_data(const mjModel* m) { return mj_makeData(m); }
void shim_delete_data(mjData* d) { mj_deleteData(d); }
void shim_delete_model(mjModel* m) { mj_deleteModel(m); }
void shim_reset_data(const mjModel* m, mjData* d) { mj_resetData(m, d); }
void shim_forward(const mjModel* m, mjData* d) { mj_forward(m, d); }
void shim_step(const mjModel* m, mjData* d) { mj_step(m, d); }
void shim_kinematics(const mjModel* m, mjData* d) { mj_kinematics(m, d); }
void shim_com_pos(const mjModel* m, mjData* d) { mj_comPos(m, d); }
int shim_name2id(const mjModel* m, int type, const char* name) { return mj_name2id(m, type, name); }
int shim_body_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_BODY, name); }
int shim_joint_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_JOINT, name); }
int shim_geom_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_GEOM, name); }
int shim_actuator_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_ACTUATOR, name); }
int shim_tendon_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_TENDON, name); }
int shim_equality_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_EQUALITY, name); }
int shim_sensor_id(const mjModel* m, const char* name) { return mj_name2id(m, mjOBJ_SENSOR, name); }
int shim_cnstr_equality(void) { return mjCNSTR_EQUALITY; }
const char* shim_body_name(const mjModel* m, int id) { return mj_id2name(m, mjOBJ_BODY, id); }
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
int shim_ngeom(const mjModel* m) { return m->ngeom; }
int shim_ncon(const mjData* d) { return d->ncon; }
int shim_nefc(const mjData* d) { return d->nefc; }
double shim_time(const mjData* d) { return d->time; }

const int* shim_jnt_qposadr(const mjModel* m) { return m->jnt_qposadr; }
const int* shim_jnt_dofadr(const mjModel* m) { return m->jnt_dofadr; }
const double* shim_jnt_range(const mjModel* m) { return m->jnt_range; }
const double* shim_tendon_lengthspring(const mjModel* m) { return m->tendon_lengthspring; }
const double* shim_tendon_stiffness(const mjModel* m) { return m->tendon_stiffness; }
const double* shim_body_mass(const mjModel* m) { return m->body_mass; }
const int* shim_body_rootid(const mjModel* m) { return m->body_rootid; }
const int* shim_body_jntadr(const mjModel* m) { return m->body_jntadr; }
const int* shim_body_mocapid(const mjModel* m) { return m->body_mocapid; }
const int* shim_geom_bodyid(const mjModel* m) { return m->geom_bodyid; }
const int* shim_geom_contype(const mjModel* m) { return m->geom_contype; }
void shim_set_eq_data0(mjModel* m, int eq_id, double val) { m->eq_data[mjNEQDATA * eq_id] = val; }
double* shim_dof_frictionloss(mjModel* m) { return m->dof_frictionloss; }

double* shim_qpos(mjData* d) { return d->qpos; }
double* shim_qvel(mjData* d) { return d->qvel; }
double* shim_ctrl(mjData* d) { return d->ctrl; }
double* shim_xpos(mjData* d) { return d->xpos; }
double* shim_xmat(mjData* d) { return d->xmat; }
double* shim_xanchor(mjData* d) { return d->xanchor; }
double* shim_subtree_com(mjData* d) { return d->subtree_com; }
const double* shim_ten_length(const mjData* d) { return d->ten_length; }
const double* shim_actuator_force(const mjData* d) { return d->actuator_force; }
double* shim_xfrc_applied(mjData* d) { return d->xfrc_applied; }
const double* shim_xquat(const mjData* d) { return d->xquat; }
const double* shim_sensordata(const mjData* d) { return d->sensordata; }
const int* shim_sensor_adr(const mjModel* m) { return m->sensor_adr; }
const int* shim_sensor_dim(const mjModel* m) { return m->sensor_dim; }
int shim_nsensordata(const mjModel* m) { return m->nsensordata; }
int shim_get_eq_active(const mjData* d, int id) { return d->eq_active[id] ? 1 : 0; }
void shim_set_eq_active(mjData* d, int id, int on) { d->eq_active[id] = on ? 1 : 0; }
const int* shim_efc_type(const mjData* d) { return d->efc_type; }
const int* shim_efc_id(const mjData* d) { return d->efc_id; }
const double* shim_efc_force(const mjData* d) { return d->efc_force; }

void shim_contact_info(const mjData* d, int idx, int* g1, int* g2, double* pos3) {
    const mjContact* c = &d->contact[idx];
    *g1 = c->geom1;
    *g2 = c->geom2;
    pos3[0] = c->pos[0];
    pos3[1] = c->pos[1];
    pos3[2] = c->pos[2];
}
