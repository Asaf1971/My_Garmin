#include "../src/navigation_render/button_controls.h"
#include "../src/navigation_render/ui_layout.h"

#include <cassert>

int main() {
    assert(!nav_ui::powerOffEyesClosed(0));
    assert(!nav_ui::powerOffEyesClosed(2799));
    assert(nav_ui::powerOffEyesClosed(2800));
    assert(nav_ui::powerOffEyesClosed(2999));
    assert(!nav_ui::powerOffEyesClosed(3000));
    core::NavigationStateMachine state;
    std::string selection = "NAVIGATION";
    nav_ui::ButtonControls buttons;
    state.update(1.0);
    assert(state.transition_to(core::SystemState::NAV_RECORDING));
    state.toggle_record_or_pause();
    buttons.update(nav_ui::Button::BOTTOM, true, 100, state, selection, true);
    buttons.update(nav_ui::Button::BOTTOM, true, 4100, state, selection, true);
    assert(buttons.takePowerOffRequest());
    assert(!buttons.takePowerOffRequest());
    assert(state.state == core::SystemState::NAV_RECORDING);
    assert(state.nav_substate == core::NavSubState::RECORDING);

    state.stop_recording();
    assert(state.transition_to(core::SystemState::POWER_OFF));
    buttons.update(nav_ui::Button::BOTTOM, false, 4200, state, selection, true);
    buttons.update(nav_ui::Button::BOTTOM, true, 5000, state, selection, true);
    buttons.update(nav_ui::Button::BOTTOM, true, 9000, state, selection, true);
    assert(state.state == core::SystemState::POWER_OFF);
    assert(!buttons.takePowerOffRequest());
    buttons.update(nav_ui::Button::BOTTOM, false, 9100, state, selection, true);
    buttons.update(nav_ui::Button::BOTTOM, true, 10000, state, selection);
    buttons.update(nav_ui::Button::BOTTOM, true, 14000, state, selection);
    assert(state.state == core::SystemState::POWER_ON);
}
