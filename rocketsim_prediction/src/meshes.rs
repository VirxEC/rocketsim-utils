//! Collision meshes that the predictor decompresses on first use.

use include_flate::flate;
use rocketsim::GameMode;

macro_rules! mesh_group {
    ($($path:literal),+ $(,)?) => {
        [$({
            flate!(static MESH: IFlate from $path with deflate);
            MESH.decoded()
        }),+]
    };
}

pub fn init() -> std::io::Result<()> {
    if rocketsim::is_initialized() {
        return Ok(());
    }

    let soccar = mesh_group!(
        "../collision_meshes/soccar/mesh_0.cmf",
        "../collision_meshes/soccar/mesh_1.cmf",
        "../collision_meshes/soccar/mesh_2.cmf",
        "../collision_meshes/soccar/mesh_3.cmf",
        "../collision_meshes/soccar/mesh_4.cmf",
        "../collision_meshes/soccar/mesh_5.cmf",
        "../collision_meshes/soccar/mesh_6.cmf",
        "../collision_meshes/soccar/mesh_7.cmf",
        "../collision_meshes/soccar/mesh_8.cmf",
        "../collision_meshes/soccar/mesh_9.cmf",
        "../collision_meshes/soccar/mesh_10.cmf",
        "../collision_meshes/soccar/mesh_11.cmf",
        "../collision_meshes/soccar/mesh_12.cmf",
        "../collision_meshes/soccar/mesh_13.cmf",
        "../collision_meshes/soccar/mesh_14.cmf",
        "../collision_meshes/soccar/mesh_15.cmf",
    );
    let hoops = mesh_group!(
        "../collision_meshes/hoops/mesh_0.cmf",
        "../collision_meshes/hoops/mesh_1.cmf",
        "../collision_meshes/hoops/mesh_2.cmf",
        "../collision_meshes/hoops/mesh_3.cmf",
        "../collision_meshes/hoops/mesh_4.cmf",
        "../collision_meshes/hoops/mesh_5.cmf",
        "../collision_meshes/hoops/mesh_6.cmf",
        "../collision_meshes/hoops/mesh_7.cmf",
        "../collision_meshes/hoops/mesh_8.cmf",
        "../collision_meshes/hoops/mesh_9.cmf",
        "../collision_meshes/hoops/mesh_10.cmf",
        "../collision_meshes/hoops/mesh_11.cmf",
    );
    let dropshot = mesh_group!(
        "../collision_meshes/dropshot/mesh_0.cmf",
        "../collision_meshes/dropshot/mesh_1.cmf",
    );

    rocketsim::init_from_mem(
        [
            (GameMode::Soccar, soccar.as_slice()),
            (GameMode::Hoops, hoops.as_slice()),
            (GameMode::Dropshot, dropshot.as_slice()),
        ],
        true,
    )
}
