# Data-collection world layouts

World layouts (sobits_sim_worlds ADR 0006) for VLA data collection: `rcw2026_data_collection`,
`rcjo2026_data_collection`, `rcw2026_arena_can`, `rcw2026_arena_closed_can`. They are private: the `*.yaml` files here
are kept out of git (`.gitignore`) and are uploaded only to the private Hugging Face dataset.

sobits_sim_worlds finds them through the ament resource `sobits_sim_worlds_layouts` this package registers
(CMakeLists.txt), so `world_model:=rcw2026_data_collection` works as for its own layouts. They use its shells
(`rcw2026_arena_infra`, `rcjo2025_arena_infra`) and models; `extends:` may name its layouts. The installed copy is
made at build time: after editing a layout here, rebuild sobits_vla_common.
