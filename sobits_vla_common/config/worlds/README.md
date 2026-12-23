# Data-collection world layouts

World layouts (sobits_sim_worlds ADR 0006) for VLA data collection: `rcjo2026_data_collection` (rcjo2026_arena with
less furniture). A world is furniture only: what differed from an arena by its objects is a task of `config/tasks`
(`rcw2026_data_collection` was rcw2026_arena: its tasks name that world; `rcw2026_arena_can` / `_closed_can` are
`world_model:=rcw2026_arena world_task:=sobits_vla_common/tomato_can_trashbin`, with `world_closed:=true` for the
closed room). The layouts are private: the `*.yaml` files here
are kept out of git (`.gitignore`) and are uploaded only to the private Hugging Face dataset.

sobits_sim_worlds finds them through the ament resource `sobits_sim_worlds_layouts` this package registers
(CMakeLists.txt), so `world_model:=rcjo2026_data_collection` works as for its own layouts. They use its shells
(`rcw2026_arena_infra`, `rcjo2025_arena_infra`) and models; `extends:` may name its layouts. The installed copy is
made at build time: after editing a layout here, rebuild sobits_vla_common.
