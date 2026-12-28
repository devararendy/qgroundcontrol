# ============================================================================
# Joystick Module
# Game controller and joystick input support
# ============================================================================

target_sources(
    ${CMAKE_PROJECT_NAME}
    PRIVATE
        ForceFeedback/ForceFeedback.cc
        ForceFeedback/ForceFeedback.h
        ForceFeedback/ForceOutput.cc
        ForceFeedback/ForceOutput.h
        ForceFeedback/PidDescriptor.cc
        ForceFeedback/PidDescriptor.h
        ForceFeedback/SteeringForceModel.cc
        ForceFeedback/SteeringForceModel.h
        ForceFeedback/SteeringTelemetry.cc
        ForceFeedback/SteeringTelemetry.h
        Joystick.cc
        Joystick.h
        JoystickManager.cc
        JoystickManager.h
)

target_include_directories(
    ${CMAKE_PROJECT_NAME}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/ForceFeedback
)

target_sources(
    ${CMAKE_PROJECT_NAME}
    PRIVATE
        JoystickSDL.cc
        JoystickSDL.h
)
