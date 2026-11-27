mod game_rotation;
mod quat_ext;

pub(crate) use game_rotation::{
    game_quat_normalize_scalar, game_set_rotation_scalar_columns, quat_from_basis_columns,
};
pub(crate) use quat_ext::QuatExt;
