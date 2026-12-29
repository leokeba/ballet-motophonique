#include "motophonique/views.h"

namespace motophonique {

namespace {

// Each motor's paths, as string literals the views keep.
#define MOTOPHONIQUE_PATHS(n)                                                                                   \
    {"Motor " #n,                "/motors/" #n "/speed",        "/motors/" #n "/rpm",    "/motors/" #n "/state", \
     "/motors/" #n "/position",  "/motors/" #n "/target",       "/motors/" #n "/pingPong/on",                    \
     "/motors/" #n "/pingPong/span", "/motors/" #n "/hold", "/motors/" #n "/limitNotice",               \
     "/motors/" #n "/mode", "/motors/" #n "/problem", "/motors/" #n "/moveSpeed",                 \
     "/motors/" #n, "/drivers/" #n}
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
    const char* mode;
    const char* problem;
    const char* moveSpeed;
    const char* page;
    const char* driver;
};
const Paths kPaths[Motors::kMax] = {MOTOPHONIQUE_PATHS(1), MOTOPHONIQUE_PATHS(2), MOTOPHONIQUE_PATHS(3),
                                    MOTOPHONIQUE_PATHS(4), MOTOPHONIQUE_PATHS(5), MOTOPHONIQUE_PATHS(6),
                                    MOTOPHONIQUE_PATHS(7), MOTOPHONIQUE_PATHS(8)};
#undef MOTOPHONIQUE_PATHS

}  // namespace

void addViews(tesserui::Views& views, const Motors& motors) {
    auto& page = views.page("overview", "Overview").icon("motor");
    // First, so it is on the screen without scrolling, on a phone too.
    page.card("All motors").node("/motors/stop");
    page.hint("wide", true);  // the card's: across the page, the motors below
    for (int i = 0; i < motors.count && i < Motors::kMax; i++) {
        // One card per motor: its state, what controls it and its Stop first,
        // then what is wrong, the speed full width across it (its range spans
        // 0, so a drag snaps back to a stop), the speed now and the position,
        // and what a master's CC mappings write (docs/DESIGN.md section 5.4).
        // The driver absent, the speed is dead.
        auto& card = page.card(kPaths[i].label);
        card.row().node(kPaths[i].state).node(kPaths[i].mode).node(kPaths[i].hold);
        card.node(kPaths[i].problem);
        card.widget("slider", kPaths[i].speed).hint("enabledWhen", "state!=absent");
        card.node(kPaths[i].limitNotice);
        card.row()
            .widget("readout", kPaths[i].rpm, "Now")
            .widget("readout", kPaths[i].position, "Position");
        card.row().widget("number", kPaths[i].target, "Go to").widget("number", kPaths[i].moveSpeed, "Move speed");
        card.row()
            .widget("toggle", kPaths[i].pingPongOn, "Ping-pong")
            .widget("number", kPaths[i].pingPongSpan, "Amplitude");
        // The rest is a tap away: the moves, the re-zero and the settings, and
        // the driver's currents and microsteps. Links read nothing of either.
        card.row().widget("link", kPaths[i].page, "More controls").widget("link", kPaths[i].driver, "Driver");
    }
}

}  // namespace motophonique
