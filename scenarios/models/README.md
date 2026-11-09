Gazebo models of the project (added to `GZ_SIM_RESOURCE_PATH` and used as `PX4_GZ_MODELS`
by `scenarios/common.py` when a run asks for them):

- `x500_wind_base`, `x500_wind`: the PX4 x500 (copied from PX4-gazebo-models) with
  `<enable_wind>true</enable_wind>` on `base_link`, for the `WindEffects` run
  (`scenarios/wind.yaml`, airframe `4090_gz_x500_wind` in the PX4 branch).
