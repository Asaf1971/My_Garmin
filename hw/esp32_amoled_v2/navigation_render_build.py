Import("env")

from pathlib import Path

project = Path(env.subst("$PROJECT_DIR")).resolve()
core = project.parents[1] / "cpp_core_parity"
env.Append(CPPPATH=[str(core)])
env.BuildSources(
    "$BUILD_DIR/navigation_render_core",
    str(core),
    src_filter=["+<comm_and_io.cpp>", "+<nav_core.cpp>", "+<state_machine.cpp>"],
)
