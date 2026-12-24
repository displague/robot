use std::path::PathBuf;
use sim_tendon_rs::Sim;

fn main() {
    let xml = PathBuf::from("sim/robot.xml");
    let mut sim = Sim::load_xml(&xml).expect("load sim/robot.xml");
    sim.reset();
    let (nbody, nq, nv, nu, ntendon) = sim.dims();
    println!(
        "sim_tendon_rs scaffold: {nbody} bodies, nq={nq}, nv={nv}, nu={nu}, ntendon={ntendon}, dt={}",
        sim.timestep()
    );
}
