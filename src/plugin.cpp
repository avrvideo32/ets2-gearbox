#include "scssdk.h"
#include "scssdk_input.h"
#include "scssdk_telemetry.h"

#include "input_device.h"
#include "telemetry.h"

namespace
{
    ecodrive::InputDevice g_input_device;
    ecodrive::Telemetry g_telemetry(g_input_device);

    scs_log_t g_input_log = nullptr;
    scs_log_t g_telemetry_log = nullptr;
    bool g_input_api_active = false;
    bool g_telemetry_api_active = false;

    void log_message(scs_log_t logger, const char* message)
    {
        if (logger)
            logger(SCS_LOG_TYPE_message, message);
    }
}


extern "C"
{

    SCSAPI_RESULT scs_input_init(
        const scs_u32_t version,
        const scs_input_init_params_t* const params)
    {
        if (!params)
            return SCS_RESULT_invalid_parameter;


        if (version != SCS_INPUT_VERSION_1_00)
            return SCS_RESULT_unsupported;


        const auto* params_v100 =
            static_cast<const scs_input_init_params_v100_t*>(
                params);


        if (g_input_api_active)
            return SCS_RESULT_already_registered;

        g_input_log = params_v100->common.log;
        log_message(g_input_log,
            "EcoDrive: initializing SCS Input API.");


        const scs_result_t result =
            g_input_device.register_device(
                params_v100->register_device);


        if (result != SCS_RESULT_ok)
        {
            log_message(g_input_log,
                "EcoDrive: failed to register input device.");
            g_input_log = nullptr;
            return result;
        }

        g_input_api_active = true;
        log_message(g_input_log,
            "EcoDrive: semantic input device registered.");


        return SCS_RESULT_ok;
    }


    SCSAPI_VOID scs_input_shutdown()
    {
        // Input and telemetry have independent SCS lifecycles. Clear the
        // controller's mode assumption before shutdown drops queued toggles.
        g_telemetry.on_input_device_shutdown();
        g_input_device.shutdown();
        g_input_api_active = false;
        log_message(g_input_log,
            "EcoDrive: SCS Input API shutdown.");
        g_input_log = nullptr;
    }


    SCSAPI_RESULT scs_telemetry_init(
        const scs_u32_t version,
        const scs_telemetry_init_params_t* const params)
    {
        if (!params)
            return SCS_RESULT_invalid_parameter;


        if (version != SCS_TELEMETRY_VERSION_1_01 &&
            version != SCS_TELEMETRY_VERSION_1_00)
        {
            return SCS_RESULT_unsupported;
        }


        const auto* params_v100 =
            static_cast<const scs_telemetry_init_params_v100_t*>(
                params);


        if (g_telemetry_api_active)
            return SCS_RESULT_already_registered;

        g_telemetry_log = params_v100->common.log;
        log_message(g_telemetry_log,
            "EcoDrive: initializing SCS Telemetry API.");


        const scs_result_t result =
            g_telemetry.initialize(
                *params_v100);


        if (result != SCS_RESULT_ok)
        {
            log_message(g_telemetry_log,
                "EcoDrive: failed to initialize telemetry.");
            g_telemetry_log = nullptr;
            return result;
        }

        g_telemetry_api_active = true;
        log_message(g_telemetry_log,
            "EcoDrive: telemetry channels registered.");


        return SCS_RESULT_ok;
    }


    SCSAPI_VOID scs_telemetry_shutdown()
    {
        g_telemetry.shutdown();
        g_telemetry_api_active = false;

        log_message(g_telemetry_log,
            "EcoDrive: SCS Telemetry API shutdown.");
        g_telemetry_log = nullptr;
    }

}