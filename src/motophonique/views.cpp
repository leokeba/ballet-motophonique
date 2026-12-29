#include "motophonique/views.h"

namespace motophonique {

namespace {

// Each motor's paths, as string literals the views keep.
#define MOTOPHONIQUE_PATHS(n)                                                                                   \
    {"Motor " #n,                "/motors/" #n "/speed",        "/motors/" #n "/rpm",    "/motors/" #n "/state", \
     "/motors/" #n "/position",  "/motors/" #n "/target",       "/motors/" #n "/pingPong/on",                    \
     "/motors/" #n "/pingPong/span", "/motors/" #n "/hold", "/motors/" #n "/limitNotice"}
struct Paths {
    const char* label;
    const char* speed;
    const char* rpm;
    const char* state;
    const char* position;
    const char* target;
    const char* pingPongOn;
    const char* pingPongSpan;
    const char* hold;
    const char* limitNotice;
};
const Paths kPaths[Motors::kMax] = {MOTOPHONIQUE_PATHS(1), MOTOPHONIQUE_PATHS(2), MOTOPHONIQUE_PATHS(3),
                                    MOTOPHONIQUE_PATHS(4), MOTOPHONIQUE_PATHS(5), MOTOPHONIQUE_PATHS(6),
                                    MOTOPHONIQUE_PATHS(7), MOTOPHONIQUE_PATHS(8)};
#undef MOTOPHONIQUE_PATHS

}  // namespace

void addViews(tesserui::Views& views, const Motors& motors) {
    auto& page = views.page("overview", "Overview").icon("motor");
    for (int i = 0; i < motors.count && i < Motors::kMax; i++) {
        // One card per motor: the speed full width across it (its range spans
        // 0, so a drag snaps back to a stop), the speed now, the position and
        // the state in tiles below it, what a master's CC mappings write
        // (docs/DESIGN.md section 5.4), and its Stop. The driver absent, the
        // speed is dead.
        auto& card = page.card(kPaths[i].label);
        card.widget("slider", kPaths[i].speed).hint("enabledWhen", "state!=absent");
        card.node(kPaths[i].limitNotice);
        card.row()
            .widget("readout", kPaths[i].rpm, "Now")
            .widget("readout", kPaths[i].position, "Position")
            .node(kPaths[i].state);
        card.row()
            .widget("number", kPaths[i].target, "Go to")
            .widget("toggle", kPaths[i].pingPongOn, "Ping-pong")
            .widget("number", kPaths[i].pingPongSpan, "Amplitude");
        card.node(kPaths[i].hold);
    }
    page.node("/motors/stop");
}

}  // namespace motophonique
