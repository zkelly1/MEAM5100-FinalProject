# MEAM5100 Final Project

## Repository layout

- `admin/course_materials/`: supplied lectures, examples, labs, and project instructions.
- `admin/project_documents/`: project planning and working documents.
- `media/`: images, videos, and design renders.
- `code/src/`: robot source code.
- `code/test/`: code tests.
- `code/sim/`: simulation configuration, generators, worlds, and previews.
- `submission/`: report source and submission artifacts.

Project files and folders use snake_case. Tool-managed dotfiles retain their required names.

## Simulation

Open `code/sim/world/worlds/sportsball.wbt` in Webots. Each cube has a measured
mass of 10 g (0.010 kg). See [simulation notes](code/sim/world/readme.md) for
configuration, assumptions, and regeneration instructions.
