# Notes

One note per area. Start with `core.md` if you are new to the code; the rest can be read
on demand. Every number in these notes comes from a file under `results/` or from the
verification runs, and each note states its own limitations.

| note | read this for |
|---|---|
| [core.md](core.md) | the package API, the default setting, the headline numbers, and the units |
| [data_and_cache.md](data_and_cache.md) | the `data/` and `cache/` layout, and where every cached file came from |
| [design_questions.md](design_questions.md) | the three proposal experiments: points, solver, chaining |
| [evaluation_failure_analysis.md](evaluation_failure_analysis.md) | how trajectories are scored and how the cap02 / cap03 failure is attributed |
| [plane_lag.md](plane_lag.md) | why tracked table points lag, and why that shortens the rotation |
| [optional.md](optional.md) | PromptDA, Video Depth Anything, other trackers, ICP |
| [demo.md](demo.md) | how the demo videos are rendered and what the stills show |
| [colab.md](colab.md) | how to run the GPU models on Colab and import their outputs |
| [verification.md](verification.md) | the independent re-checks of the published numbers |
| [provenance/](provenance/) | hashes and run records for the cached model outputs |

Suggested order for a first read: `core.md` → `data_and_cache.md` → the two result notes
(`design_questions.md`, `evaluation_failure_analysis.md`) → `plane_lag.md`. The optional
studies, demo and Colab notes are independent of that path.
