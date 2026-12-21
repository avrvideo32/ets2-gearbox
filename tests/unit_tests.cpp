#if defined(_USRDLL) || defined(SCS_PLUGIN_EXPORTS)
#error "ecodrive_unit_tests must not inherit plugin DLL export definitions"
#endif

#include "adaptive_learner.h"
#include "learning_storage.h"
#include "truck_knowledge.h"
#include "coasting_controller.h"
#include "config.h"
#include "input_device.h"
#include "shifter.h"
#include "shift_types.h"
#include "trip_tracker.h"
#include "telemetry_registration.h"
#include "telemetry.h"
#include "telemetry_trace.h"
#include "time_source.h"
#include "file_logger.h"
#include "frame_processor.h"
#include "file_path_utils.h"
#include "persistence_store.h"
#include "scssdk_input.h"
#include "scssdk_telemetry.h"
#include "common/scssdk_telemetry_common_configs.h"

#include <Windows.h>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <utility>
#include <cmath>
#include <functional>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <streambuf>
#include <stdexcept>
#include <utility>
#include <string>
#include <thread>
#include <condition_variable>
#include <vector>
#include <algorithm>

namespace test
{
struct TestCase
{
    const char* name;
    void (*run)();
};

inline std::vector<TestCase>& registry()
{
    static std::vector<TestCase> cases;
    return cases;
}

struct Registrar
{
    Registrar(const char* name, void (*run)())
    {
        registry().push_back({name, run});
    }
};

inline int& failure_count()
{
    static int value = 0;
    return value;
}

inline void check(
    bool condition,
    const char* expression,
    const char* file,
    int line)
{
    if (!condition)
    {
        ++failure_count();
        std::cerr << file << ':' << line
                  << ": CHECK failed: " << expression << '\n';
    }
}

inline int run_all(
    const std::string& filter = {},
    const std::string& exclude = {})
{
    int passed = 0;
    int executed = 0;
    for (const TestCase& test_case : registry())
    {
        const std::string name = test_case.name;
        if (!filter.empty() && name.find(filter) == std::string::npos)
            continue;
        if (!exclude.empty() && name.find(exclude) != std::string::npos)
            continue;

        ++executed;
        const int before = failure_count();
        try
        {
            test_case.run();
        }
        catch (const std::exception& error)
        {
            ++failure_count();
            std::cerr << "[EXCEPTION] " << test_case.name
                      << ": " << error.what() << '\n';
        }
        catch (...)
        {
            ++failure_count();
            std::cerr << "[EXCEPTION] " << test_case.name
                      << ": unknown exception\n";
        }

        if (failure_count() == before)
        {
            ++passed;
            std::cout << "[PASS] " << test_case.name << '\n';
        }
        else
        {
            std::cout << "[FAIL] " << test_case.name << '\n';
        }
    }

    if (executed == 0)
    {
        std::cerr << "No test cases matched the requested filter.\n";
        return 2;
    }
    std::cout << "\n" << passed << "/" << executed
              << " selected test cases passed; " << failure_count()
              << " assertion(s) failed.\n";
    return failure_count() == 0 ? 0 : 1;
}
}

#define TEST_CASE(name) \
    void name(); \
    const test::Registrar register_##name(#name, name); \
    void name()

#define CHECK(expression) \
    test::check(static_cast<bool>(expression), #expression, __FILE__, __LINE__)

#define CHECK_EQ(actual, expected) \
    test::check(((actual) == (expected)), #actual " == " #expected, __FILE__, __LINE__)

#define CHECK_NEAR(actual, expected, tolerance) \
    test::check( \
        std::isfinite(static_cast<double>(actual)) && \
        std::fabs(static_cast<double>(actual) - static_cast<double>(expected)) <= \
            static_cast<double>(tolerance), \
        #actual " ~= " #expected, __FILE__, __LINE__)

namespace
{
using namespace ecodrive;

class ManualTimeSource final : public TimeSource
{
public:
    ManualTimeSource()
        : monotonic_(std::chrono::seconds(1000)),
          wall_(std::chrono::seconds(1800000000))
    {
    }

    std::chrono::steady_clock::time_point monotonic_now() const override
    {
        return monotonic_;
    }

    std::chrono::system_clock::time_point wall_now() const override
    {
        return wall_;
    }

    void advance(std::chrono::steady_clock::duration elapsed)
    {
        monotonic_ += elapsed;
        wall_ += std::chrono::duration_cast<std::chrono::system_clock::duration>(
            elapsed);
    }

private:
    std::chrono::steady_clock::time_point monotonic_;
    std::chrono::system_clock::time_point wall_;
};

void quiet_log(const char*)
{
}

std::vector<std::string> g_config_log_messages;

SCSAPI_VOID capture_config_log(const scs_log_type_t, const scs_string_t message)
{
    if (message)
        g_config_log_messages.emplace_back(message);
}

PowertrainContext standard_powertrain()
{
    PowertrainContext context;
    context.differential_ratio = 3.5f;
    context.wheel_radius = 0.5f;
    context.rpm_limit = 2300.0f;
    context.forward_ratios = {4.0f, 3.0f, 2.2f, 1.7f, 1.3f, 1.0f};
    return context;
}

scs_result_t poll_input(
    InputDevice& input,
    scs_input_event_t& event,
    scs_u32_t flags = 0)
{
    return input.handle_event(&event, flags);
}

void complete_restore_with_fresh_clutch_readback(
    CoastingController& coasting,
    InputDevice& input,
    int confirmed_gear,
    int effective_max_gear,
    float current_speed,
    const Config& config,
    const std::function<void(const char*)>& logger)
{
    if (coasting.is_automatic_gearbox_handoff())
    {
        scs_input_event_t event{};
        bool mode_press_seen = input.gearbox_mode_toggle_press_count() > 0;
        for (int attempt = 0; attempt < 6 && !mode_press_seen; ++attempt)
        {
            const scs_result_t result =
                poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame);
            CHECK_EQ(result, SCS_RESULT_ok);
            if (result == SCS_RESULT_ok &&
                event.input_index == 5u &&
                event.value_bool.value != 0)
                mode_press_seen = true;
        }
        CHECK(mode_press_seen);
        if (mode_press_seen)
        {
            CHECK_EQ(
                poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
                SCS_RESULT_ok);
            CHECK_EQ(event.input_index, 5u);
            CHECK_EQ(event.value_bool.value, 0);
        }

        if (coasting.is_restore_in_progress())
        {
            bool shift_in_progress = false;
            int requested_gear = 0;
            ShiftPurpose purpose = ShiftPurpose::none;
            float shift_wait_updates = 0.0f;
            coasting.update_restore_logic(
                input, 0, true, effective_max_gear, config, logger,
                shift_in_progress, requested_gear, purpose,
                shift_wait_updates, 2.0f);
            CHECK(!shift_in_progress);
            CHECK_EQ(purpose, ShiftPurpose::none);
            CHECK_EQ(
                poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
                SCS_RESULT_ok);
            CHECK_EQ(event.input_index, 6u);
            CHECK(event.value_bool.value != 0);
            CHECK_EQ(
                poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
                SCS_RESULT_ok);
            CHECK_EQ(event.input_index, 6u);
            CHECK_EQ(event.value_bool.value, 0);
        }

        CHECK(coasting.accept_automatic_gear_selection(
            input, confirmed_gear, effective_max_gear, current_speed,
            standard_powertrain(), config, logger));
        CHECK(coasting.is_automatic_gearbox_handoff());
        CHECK(!input.is_clutch_held());

        // Safe selection schedules the return toggle, but Sequential gear
        // commands stay blocked until SCS actually emits its press.
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 5u);
        CHECK(event.value_bool.value != 0);
        coasting.update_automatic_gearbox_mode(input, config, logger);
        CHECK(!coasting.is_automatic_gearbox_handoff());
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 5u);
        CHECK_EQ(event.value_bool.value, 0);
        return;
    }

    // Sequential recovery remains in use for externally selected neutral
    // and neutral restoration that did not originate from cruise sailing.
    coasting.observe_effective_clutch(1.0f, 100);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::restore, confirmed_gear,
        effective_max_gear, config, logger);
    coasting.observe_effective_clutch(1.0f, 101);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose shift_purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, confirmed_gear, false, effective_max_gear, config, logger,
        shift_in_progress, requested_gear, shift_purpose, shift_wait_updates,
        static_cast<float>(config.restore_wait_updates) + 1.0f);
}

class FailingReadBuffer final : public std::streambuf
{
public:
    FailingReadBuffer(std::string content, std::size_t fail_after)
        : content_(std::move(content)), fail_after_(fail_after)
    {
    }

protected:
    int_type underflow() override
    {
        if (gptr() != nullptr && gptr() < egptr())
            return traits_type::to_int_type(*gptr());

        if (position_ >= fail_after_)
            throw std::runtime_error("simulated partial config-file read");

        if (position_ >= content_.size())
            return traits_type::eof();

        current_ = content_[position_++];
        setg(&current_, &current_, &current_ + 1);
        return traits_type::to_int_type(current_);
    }

private:
    std::string content_;
    std::size_t fail_after_ = 0;
    std::size_t position_ = 0;
    char current_ = 0;
};
}


struct FakeTelemetryRegistrationApi
{
    int channel_calls = 0;
    int event_calls = 0;
    int fail_channel_call = 0;
    int fail_event_call = 0;
    scs_result_t channel_failure = SCS_RESULT_unsupported_type;
    scs_result_t event_failure = SCS_RESULT_not_now;
    std::vector<std::string> registered_channels;
    std::vector<std::string> unregistered_channels;
    std::vector<scs_event_t> registered_events;
    std::vector<scs_telemetry_event_callback_t> registered_event_callbacks;
    std::vector<scs_event_t> unregistered_events;
    std::vector<std::string> log_messages;
};

FakeTelemetryRegistrationApi* g_fake_telemetry_registration = nullptr;

SCSAPI_RESULT fake_register_telemetry_channel(
    const scs_string_t name, const scs_u32_t, const scs_value_type_t,
    const scs_u32_t, const scs_telemetry_channel_callback_t,
    const scs_context_t)
{
    if (!g_fake_telemetry_registration)
        return SCS_RESULT_generic_error;
    auto& state = *g_fake_telemetry_registration;
    ++state.channel_calls;
    if (state.channel_calls == state.fail_channel_call)
        return state.channel_failure;
    state.registered_channels.emplace_back(name ? name : "");
    return SCS_RESULT_ok;
}

SCSAPI_RESULT fake_unregister_telemetry_channel(
    const scs_string_t name, const scs_u32_t, const scs_value_type_t)
{
    if (!g_fake_telemetry_registration)
        return SCS_RESULT_generic_error;
    g_fake_telemetry_registration->unregistered_channels.emplace_back(name ? name : "");
    return SCS_RESULT_ok;
}

SCSAPI_RESULT fake_register_telemetry_event(
    const scs_event_t event, const scs_telemetry_event_callback_t callback,
    const scs_context_t)
{
    if (!g_fake_telemetry_registration)
        return SCS_RESULT_generic_error;
    auto& state = *g_fake_telemetry_registration;
    ++state.event_calls;
    if (state.event_calls == state.fail_event_call)
        return state.event_failure;
    state.registered_events.push_back(event);
    state.registered_event_callbacks.push_back(callback);
    return SCS_RESULT_ok;
}

SCSAPI_RESULT fake_unregister_telemetry_event(const scs_event_t event)
{
    if (!g_fake_telemetry_registration)
        return SCS_RESULT_generic_error;
    g_fake_telemetry_registration->unregistered_events.push_back(event);
    return SCS_RESULT_ok;
}

SCSAPI_VOID fake_telemetry_channel_callback(
    const scs_string_t, const scs_u32_t, const scs_value_t* const,
    const scs_context_t)
{
}

SCSAPI_VOID fake_telemetry_event_callback(
    const scs_event_t, const void* const, const scs_context_t)
{
}

SCSAPI_VOID fake_telemetry_frame_end_callback(
    const scs_event_t, const void* const, const scs_context_t)
{
}


namespace ecodrive
{
struct TelemetryTestAccess
{
    static std::array<std::int64_t, 5> channel_timestamps(const Telemetry& telemetry)
    {
        return {
            telemetry.last_motor_brake_update_ns_.load(std::memory_order_relaxed),
            telemetry.last_retarder_update_ns_.load(std::memory_order_relaxed),
            telemetry.last_speed_limit_update_ns_.load(std::memory_order_relaxed),
            telemetry.last_fuel_update_ns_.load(std::memory_order_relaxed),
            [&telemetry]
            {
                std::lock_guard<std::mutex> lock(telemetry.state_mutex_);
                return telemetry.last_world_placement_update_ns_;
            }()
        };
    }

    static PowertrainContext context(const Telemetry& telemetry)
    {
        std::lock_guard<std::mutex> lock(telemetry.state_mutex_);
        return telemetry.powertrain_context_;
    }

    static float fuel(const Telemetry& telemetry)
    {
        return telemetry.fuel_.load(std::memory_order_relaxed);
    }

    static float map_scale(const Telemetry& telemetry)
    {
        return telemetry.map_scale_.load(std::memory_order_relaxed);
    }

    static bool borrowed_has_data(const Telemetry& telemetry)
    {
        return telemetry.borrowed_adaptive_prior_.has_data();
    }

    static std::uint64_t borrowed_observations(const Telemetry& telemetry)
    {
        return telemetry.borrowed_adaptive_prior_.total_observations();
    }

    static std::uint64_t local_shift_observations(const Telemetry& telemetry)
    {
        return telemetry.adaptive_learner_.total_observations();
    }

    static TruckKnowledgeCard active_truck_card(const Telemetry& telemetry)
    {
        if (telemetry.active_truck_card_index_ >=
            telemetry.truck_knowledge_catalog_.cards().size())
            return {};
        return telemetry.truck_knowledge_catalog_.cards()[
            telemetry.active_truck_card_index_];
    }

    static std::vector<TruckKnowledgeCard> truck_cards(const Telemetry& telemetry)
    {
        return telemetry.truck_knowledge_catalog_.cards();
    }

    static bool local_recommendations_enabled(const Telemetry& telemetry)
    {
        return telemetry.adaptive_learner_.recommendations_enabled();
    }

    static void set_resync_request(Telemetry& telemetry, unsigned request)
    {
        telemetry.config_.gearbox_mode_resync_request = request;
    }

    static void set_resync_counter_baseline(Telemetry& telemetry, unsigned request)
    {
        telemetry.last_processed_gearbox_mode_resync_request_ = request;
        telemetry.gearbox_mode_resync_token_initialized_ = true;
    }

    static void set_forward_gear_count(Telemetry& telemetry, int count)
    {
        telemetry.detected_forward_gears_ = count;
    }

    static bool process_resync_request(
        Telemetry& telemetry, int current_gear, float current_speed)
    {
        return telemetry.process_gearbox_mode_resync_request(
            current_gear, current_speed);
    }

    static bool resync_required(const Telemetry& telemetry)
    {
        return telemetry.gearbox_mode_resync_required_;
    }

    static bool automatic_handoff_active(const Telemetry& telemetry)
    {
        return telemetry.coasting_.is_automatic_gearbox_handoff();
    }

    static void enter_post_neutral_recovery(Telemetry& telemetry)
    {
        telemetry.coasting_.set_post_neutral_recovery(true);
    }

    static bool gearbox_mode_toggle_pending(const Telemetry& telemetry)
    {
        return telemetry.input_device_.is_gearbox_mode_toggle_pending();
    }

    static bool start_automatic_handoff(Telemetry& telemetry)
    {
        const auto logger = [](const char*) {};
        if (!telemetry.coasting_.start_cruise_sailing(
                telemetry.input_device_, 6, 9.0f, 1300.0f, 8.5f,
                telemetry.config_, logger))
        {
            return false;
        }

        scs_input_event_t event{};
        if (poll_input(
                telemetry.input_device_, event,
                SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) != SCS_RESULT_ok ||
            event.input_index != 2u || event.value_bool.value == 0)
        {
            return false;
        }
        if (poll_input(
                telemetry.input_device_, event,
                SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame) != SCS_RESULT_ok ||
            event.input_index != 2u || event.value_bool.value != 0)
        {
            return false;
        }

        telemetry.coasting_.on_shift_confirmed(
            telemetry.input_device_, ShiftPurpose::neutralize, 0, 6,
            telemetry.config_, logger);
        telemetry.coasting_.update_automatic_gearbox_mode(
            telemetry.input_device_, telemetry.config_, logger);
        return telemetry.coasting_.is_automatic_gearbox_handoff();
    }

    static void load_learning_for_truck(
        Telemetry& telemetry, const std::string& truck_id)
    {
        telemetry.load_learning_for_truck(truck_id);
    }

    static void save_learning_for_current_truck(Telemetry& telemetry)
    {
        telemetry.save_learning_for_current_truck();
    }

    static const std::string& learning_file_path(const Telemetry& telemetry)
    {
        return telemetry.learning_file_path_;
    }

    static void queue_pending_snapshot(
        Telemetry& telemetry,
        const std::string& path,
        const std::string& contents)
    {
        telemetry.persistence_store_.remember_pending_snapshot(path, contents);
    }

    static std::size_t pending_snapshot_count(const Telemetry& telemetry)
    {
        return telemetry.persistence_store_.pending_snapshot_count();
    }

    static std::string truck_knowledge_path(const Telemetry& telemetry)
    {
        return telemetry.persistence_store_.truck_knowledge_path();
    }

    static std::string pending_journal_path(const Telemetry& telemetry)
    {
        return telemetry.persistence_store_.pending_journal_path();
    }

    static std::string export_directory_path(const Telemetry& telemetry)
    {
        return telemetry.persistence_store_.export_directory_path();
    }

    static std::string persistence_module_path(const Telemetry& telemetry)
    {
        return telemetry.persistence_store_.module_path();
    }

    static std::string persistence_executable_path(const Telemetry& telemetry)
    {
        return telemetry.persistence_store_.executable_path();
    }

    static std::string read_persistence_file(
        const Telemetry& telemetry, const std::string& path)
    {
        std::string contents;
        telemetry.persistence_store_.read_file(path, contents);
        return contents;
    }

    static void prepare_active_profile(
        Telemetry& telemetry,
        const TruckKnowledgeDescriptor& active_descriptor,
        const TruckKnowledgeDescriptor& other_descriptor)
    {
        telemetry.truck_knowledge_loaded_ = true;
        telemetry.truck_configuration_incomplete_.store(
            false, std::memory_order_release);
        telemetry.truck_knowledge_file_path_ =
            telemetry.persistence_store_.truck_knowledge_path();
        const std::string profile_key = learning_profile_key(
            active_descriptor.identity, active_descriptor.forward_gears,
            active_descriptor.differential_ratio,
            active_descriptor.forward_ratios);
        telemetry.learning_truck_id_ = active_descriptor.identity;
        telemetry.learning_file_path_ =
            telemetry.persistence_store_.learning_path_for_id(profile_key);

        telemetry.truck_knowledge_catalog_ = TruckKnowledgeCatalog{};
        telemetry.active_truck_card_index_ =
            telemetry.truck_knowledge_catalog_.upsert(active_descriptor);
        const std::size_t other_index =
            telemetry.truck_knowledge_catalog_.upsert(other_descriptor);

        CHECK(telemetry.truck_knowledge_catalog_.record_valid_driving(
            telemetry.active_truck_card_index_, 300.0, 40));
        CHECK(telemetry.truck_knowledge_catalog_.record_wheel_radius(
            telemetry.active_truck_card_index_, 0.63f, 20));
        CHECK(telemetry.truck_knowledge_catalog_.record_gear_observation(
            telemetry.active_truck_card_index_, 1, 20000.0f, 0.60f,
            1450.0f, 20.0f, 0.55f, 1.0f));
        CHECK(telemetry.truck_knowledge_catalog_.begin_job(
            telemetry.active_truck_card_index_, 20000.0f));
        CHECK(telemetry.truck_knowledge_catalog_.record_job(
            telemetry.active_truck_card_index_, 20000.0f, 0.5f, 2));
        TruckShiftQuality quality;
        quality.purpose = ShiftPurpose::automatic;
        quality.from_gear = 5;
        quality.to_gear = 6;
        quality.completed = 3;
        quality.poor = 1;
        quality.average_score = 72.0;
        telemetry.truck_knowledge_catalog_.cards()[
            telemetry.active_truck_card_index_].shift_quality.push_back(quality);

        CHECK(telemetry.truck_knowledge_catalog_.record_valid_driving(
            other_index, 120.0, 12));
        CHECK(telemetry.truck_knowledge_catalog_.record_gear_observation(
            other_index, 2, 18000.0f, 0.50f,
            1300.0f, 18.0f, 0.50f, 0.0f));

        telemetry.adaptive_learner_.start_observation(
            5, 6, 20.0f, 0.50f, 0.0f, 20000.0f);
        telemetry.adaptive_learner_.finish_observation(
            20.8f, 1300.0f, false, false, {}, 2300.0f);

        {
            std::lock_guard<std::mutex> lock(telemetry.state_mutex_);
            telemetry.powertrain_context_.wheel_radius = 0.63f;
            telemetry.powertrain_context_.wheel_radius_calibrated = true;
            telemetry.powertrain_context_.learned_upshift_rpm_bias = 40.0f;
            telemetry.powertrain_context_.borrowed_cruise_rpm_floor_nudge = 15.0f;
            telemetry.powertrain_context_.learned_load_downshift_rpm_bias = 35.0f;
            telemetry.powertrain_context_.learned_upshift_confidence = 0.8f;
            telemetry.powertrain_context_.learned_downshift_confidence = 0.7f;
            telemetry.powertrain_context_.learned_upshift_samples = 12;
            telemetry.powertrain_context_.learned_downshift_samples = 8;
        }
    }

    static void set_profile_admin_requests(
        Telemetry& telemetry, unsigned export_request, unsigned reset_request)
    {
        telemetry.config_.truck_knowledge_export_request = export_request;
        telemetry.config_.truck_knowledge_reset_request = reset_request;
    }

    static void set_profile_admin_baselines(
        Telemetry& telemetry, unsigned export_request, unsigned reset_request)
    {
        telemetry.last_processed_truck_knowledge_export_request_ = export_request;
        telemetry.last_processed_truck_knowledge_reset_request_ = reset_request;
    }

    static unsigned profile_admin_export_baseline(const Telemetry& telemetry)
    {
        return telemetry.last_processed_truck_knowledge_export_request_;
    }

    static unsigned profile_admin_reset_baseline(const Telemetry& telemetry)
    {
        return telemetry.last_processed_truck_knowledge_reset_request_;
    }

    static void set_learning_file_path(
        Telemetry& telemetry, const std::string& path)
    {
        telemetry.learning_file_path_ = path;
    }

    static bool adaptive_profile_has_data(const Telemetry& telemetry)
    {
        return telemetry.adaptive_learner_.has_data();
    }

    static const TruckKnowledgeCatalog& truck_knowledge_catalog(
        const Telemetry& telemetry)
    {
        return telemetry.truck_knowledge_catalog_;
    }

    static void set_truck_configuration_incomplete(
        Telemetry& telemetry, bool incomplete)
    {
        telemetry.truck_configuration_incomplete_.store(
            incomplete, std::memory_order_release);
    }

    static std::string adaptive_profile_snapshot(const Telemetry& telemetry)
    {
        std::ostringstream snapshot;
        if (!telemetry.adaptive_learner_.save_to_stream(snapshot))
            return {};
        return snapshot.str();
    }

    static void process_profile_export(Telemetry& telemetry)
    {
        telemetry.process_truck_knowledge_export_request();
    }

    static void process_profile_reset(Telemetry& telemetry)
    {
        telemetry.process_truck_knowledge_reset_request();
    }

    static std::size_t active_card_index(const Telemetry& telemetry)
    {
        return telemetry.active_truck_card_index_;
    }

    static void save_catalogue(Telemetry& telemetry)
    {
        telemetry.save_truck_knowledge_catalog();
    }


    static void load_truck_knowledge_catalog(Telemetry& telemetry)
    {
        telemetry.load_truck_knowledge_catalog();
    }

    static void retry_pending_persistence_saves(Telemetry& telemetry, bool force)
    {
        telemetry.retry_pending_persistence_saves(force);
    }

    static std::string module_path()
    {
        char path[32768]{};
        const DWORD length = GetModuleFileNameA(
            nullptr, path, static_cast<DWORD>(sizeof(path)));
        return length == 0 || length >= sizeof(path)
            ? std::string{} : std::string(path, length);
    }
};
}

namespace
{
struct FakeSCSChannelSubscription
{
    std::string name;
    scs_u32_t index = SCS_U32_NIL;
    scs_value_type_t type = SCS_VALUE_TYPE_INVALID;
    scs_telemetry_channel_callback_t callback = nullptr;
    scs_context_t context = nullptr;
    scs_u32_t flags = SCS_TELEMETRY_CHANNEL_FLAG_none;
};

struct FakeSCSEventSubscription
{
    scs_event_t event = SCS_TELEMETRY_EVENT_invalid;
    scs_telemetry_event_callback_t callback = nullptr;
    scs_context_t context = nullptr;
};

struct FakeSCSHost
{
    std::vector<FakeSCSChannelSubscription> channels;
    std::vector<FakeSCSEventSubscription> events;
    std::vector<std::string> log_messages;
    std::string fail_channel_name;
    scs_result_t channel_failure_result = SCS_RESULT_unsupported_type;
    scs_event_t fail_event = SCS_TELEMETRY_EVENT_invalid;
    scs_result_t event_failure_result = SCS_RESULT_not_now;

    bool emit_float(const char* name, float sample)
    {
        const auto it = std::find_if(channels.begin(), channels.end(),
            [name](const auto& channel) {
                return channel.name == name && channel.type == SCS_VALUE_TYPE_float;
            });
        if (it == channels.end())
            return false;
        scs_value_t value{};
        value.type = SCS_VALUE_TYPE_float;
        value.value_float.value = sample;
        it->callback(it->name.c_str(), it->index, &value, it->context);
        return true;
    }

    bool emit_fvector(const char* name, const scs_value_fvector_t& sample)
    {
        const auto it = std::find_if(channels.begin(), channels.end(),
            [name](const auto& channel) {
                return channel.name == name && channel.type == SCS_VALUE_TYPE_fvector;
            });
        if (it == channels.end())
            return false;
        scs_value_t value{};
        value.type = SCS_VALUE_TYPE_fvector;
        value.value_fvector = sample;
        it->callback(it->name.c_str(), it->index, &value, it->context);
        return true;
    }

    bool emit_bool(const char* name, bool sample)
    {
        const auto it = std::find_if(channels.begin(), channels.end(),
            [name](const auto& channel) {
                return channel.name == name && channel.type == SCS_VALUE_TYPE_bool;
            });
        if (it == channels.end())
            return false;
        scs_value_t value{};
        value.type = SCS_VALUE_TYPE_bool;
        value.value_bool.value = sample ? 1 : 0;
        it->callback(it->name.c_str(), it->index, &value, it->context);
        return true;
    }

    bool emit_s32(const char* name, scs_s32_t sample)
    {
        const auto it = std::find_if(channels.begin(), channels.end(),
            [name](const auto& channel) {
                return channel.name == name && channel.type == SCS_VALUE_TYPE_s32;
            });
        if (it == channels.end())
            return false;
        scs_value_t value{};
        value.type = SCS_VALUE_TYPE_s32;
        value.value_s32.value = sample;
        it->callback(it->name.c_str(), it->index, &value, it->context);
        return true;
    }

    bool emit_u32(const char* name, scs_u32_t sample)
    {
        const auto it = std::find_if(channels.begin(), channels.end(),
            [name](const auto& channel) {
                return channel.name == name && channel.type == SCS_VALUE_TYPE_u32;
            });
        if (it == channels.end())
            return false;
        scs_value_t value{};
        value.type = SCS_VALUE_TYPE_u32;
        value.value_u32.value = sample;
        it->callback(it->name.c_str(), it->index, &value, it->context);
        return true;
    }

    bool emit_dplacement(const char* name, const scs_value_dplacement_t& sample)
    {
        const auto it = std::find_if(channels.begin(), channels.end(),
            [name](const auto& channel) {
                return channel.name == name && channel.type == SCS_VALUE_TYPE_dplacement;
            });
        if (it == channels.end())
            return false;
        scs_value_t value{};
        value.type = SCS_VALUE_TYPE_dplacement;
        value.value_dplacement = sample;
        it->callback(it->name.c_str(), it->index, &value, it->context);
        return true;
    }

    bool emit_frame_end()
    {
        const auto it = std::find_if(events.begin(), events.end(),
            [](const auto& event) { return event.event == SCS_TELEMETRY_EVENT_frame_end; });
        if (it == events.end())
            return false;
        it->callback(SCS_TELEMETRY_EVENT_frame_end, nullptr, it->context);
        return true;
    }

    bool emit_configuration(const scs_telemetry_configuration_t& configuration)
    {
        const auto it = std::find_if(events.begin(), events.end(),
            [](const auto& event) { return event.event == SCS_TELEMETRY_EVENT_configuration; });
        if (it == events.end())
            return false;
        it->callback(
            SCS_TELEMETRY_EVENT_configuration, &configuration, it->context);
        return true;
    }
};

FakeSCSHost* g_fake_scs_host = nullptr;

SCSAPI_RESULT fake_host_register_channel(
    const scs_string_t name, const scs_u32_t index,
    const scs_value_type_t type, const scs_u32_t flags,
    const scs_telemetry_channel_callback_t callback,
    const scs_context_t context)
{
    if (!g_fake_scs_host || !name || !callback)
        return SCS_RESULT_invalid_parameter;
    if (g_fake_scs_host->fail_channel_name == name)
        return g_fake_scs_host->channel_failure_result;
    g_fake_scs_host->channels.push_back({ name, index, type, callback, context, flags });
    return SCS_RESULT_ok;
}

SCSAPI_RESULT fake_host_unregister_channel(
    const scs_string_t name, const scs_u32_t index,
    const scs_value_type_t type)
{
    if (!g_fake_scs_host || !name)
        return SCS_RESULT_invalid_parameter;
    auto& channels = g_fake_scs_host->channels;
    const auto it = std::find_if(channels.begin(), channels.end(),
        [name, index, type](const auto& entry) {
            return entry.name == name && entry.index == index && entry.type == type;
        });
    if (it == channels.end())
        return SCS_RESULT_not_found;
    channels.erase(it);
    return SCS_RESULT_ok;
}

SCSAPI_RESULT fake_host_register_event(
    const scs_event_t event, const scs_telemetry_event_callback_t callback,
    const scs_context_t context)
{
    if (!g_fake_scs_host || !callback)
        return SCS_RESULT_invalid_parameter;
    if (g_fake_scs_host->fail_event == event)
        return g_fake_scs_host->event_failure_result;
    g_fake_scs_host->events.push_back({ event, callback, context });
    return SCS_RESULT_ok;
}

SCSAPI_RESULT fake_host_unregister_event(const scs_event_t event)
{
    if (!g_fake_scs_host)
        return SCS_RESULT_invalid_parameter;
    auto& events = g_fake_scs_host->events;
    const auto it = std::find_if(events.begin(), events.end(),
        [event](const auto& entry) { return entry.event == event; });
    if (it == events.end())
        return SCS_RESULT_not_found;
    events.erase(it);
    return SCS_RESULT_ok;
}

SCSAPI_VOID fake_host_log(const scs_log_type_t, const scs_string_t message)
{
    if (g_fake_scs_host && message)
        g_fake_scs_host->log_messages.emplace_back(message);
}

struct FakeSCSInputHost
{
    scs_input_device_t device{};
    bool registered = false;
    scs_result_t registration_result = SCS_RESULT_ok;
    std::vector<std::string> log_messages;

    void set_active(bool active) const
    {
        if (device.input_active_callback)
            device.input_active_callback(active ? 1 : 0, device.callback_context);
    }

    scs_result_t poll(scs_input_event_t& event, scs_u32_t flags) const
    {
        if (!registered || !device.input_event_callback)
            return SCS_RESULT_not_found;
        return device.input_event_callback(&event, flags, device.callback_context);
    }
};

FakeSCSInputHost* g_fake_scs_input_host = nullptr;

SCSAPI_VOID fake_input_host_log(const scs_log_type_t, const scs_string_t message)
{
    if (g_fake_scs_input_host && message)
        g_fake_scs_input_host->log_messages.emplace_back(message);
}

SCSAPI_RESULT fake_input_register_device(const scs_input_device_t* const device)
{
    if (!g_fake_scs_input_host || !device)
        return SCS_RESULT_invalid_parameter;
    if (g_fake_scs_input_host->registration_result != SCS_RESULT_ok)
        return g_fake_scs_input_host->registration_result;
    g_fake_scs_input_host->device = *device;
    g_fake_scs_input_host->registered = true;
    return SCS_RESULT_ok;
}

struct TelemetryIntegrationFixture
{
    FakeSCSHost host;
    FakeSCSInputHost input_host;
    InputDevice input;
    std::shared_ptr<const TimeSource> time_source;
    Telemetry telemetry;
    scs_result_t initialization_result = SCS_RESULT_generic_error;

    explicit TelemetryIntegrationFixture(
        const std::string& failed_channel = {},
        const std::string& config_path = {},
        std::shared_ptr<const TimeSource> injected_time_source = {},
        const std::string& game_id = "eurotrucks2")
        : time_source(injected_time_source
              ? injected_time_source
              : default_time_source()),
          telemetry(input, config_path, time_source)
    {
        host.fail_channel_name = failed_channel;
        g_fake_scs_host = &host;
        g_fake_scs_input_host = &input_host;
        CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
        input_host.set_active(true);
        scs_telemetry_init_params_v100_t params{};
        params.common.game_name = game_id == "ats"
            ? "American Truck Simulator"
            : "Euro Truck Simulator 2";
        params.common.game_id = game_id.c_str();
        params.common.game_version = SCS_MAKE_VERSION(1, 0);
        params.common.log = fake_host_log;
        params.register_for_channel = fake_host_register_channel;
        params.unregister_from_channel = fake_host_unregister_channel;
        params.register_for_event = fake_host_register_event;
        params.unregister_from_event = fake_host_unregister_event;
        initialization_result = telemetry.initialize(params);
    }

    ~TelemetryIntegrationFixture()
    {
        telemetry.shutdown();
        input.shutdown();
        g_fake_scs_host = nullptr;
        g_fake_scs_input_host = nullptr;
    }

    void emit_required_samples(
        float rpm, float speed, float effective_throttle,
        float driver_throttle, float brake, int gear, float clutch,
        bool include_driver_throttle = true, bool include_clutch = true)
    {
        CHECK(host.emit_float("truck.engine.rpm", rpm));
        CHECK(host.emit_float("truck.speed", speed));
        CHECK(host.emit_float("truck.effective.throttle", effective_throttle));
        if (include_driver_throttle)
            CHECK(host.emit_float("truck.input.throttle", driver_throttle));
        CHECK(host.emit_float("truck.input.brake", brake));
        CHECK(host.emit_s32("truck.engine.gear", gear));
        if (include_clutch)
            CHECK(host.emit_float("truck.effective.clutch", clutch));
    }
};
}


TEST_CASE(telemetry_shutdown_warns_when_deferred_persistence_snapshots_remain_unsaved)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    if (fixture.initialization_result != SCS_RESULT_ok)
        return;

    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
            "ecodrive_telemetry_shutdown_pending_retry_test";
    std::filesystem::remove_all(root);
    const std::filesystem::path blocked_destination =
        root / "blocked-snapshot.dat";
    std::filesystem::create_directories(blocked_destination);

    // Replacing an existing directory with the snapshot file is not allowed
    // on Windows, so the final retry remains pending deterministically.
    TelemetryTestAccess::queue_pending_snapshot(
        fixture.telemetry,
        blocked_destination.u8string(),
        "deferred snapshot that cannot be written");

    CHECK_EQ(TelemetryTestAccess::pending_snapshot_count(fixture.telemetry), 1u);
    fixture.telemetry.shutdown();

    CHECK_EQ(TelemetryTestAccess::pending_snapshot_count(fixture.telemetry), 1u);
    const auto warning = std::find_if(
        fixture.host.log_messages.begin(),
        fixture.host.log_messages.end(),
        [](const std::string& message)
        {
            return message.find(
                "unsaved after the final shutdown retry") != std::string::npos;
        });
    CHECK(warning != fixture.host.log_messages.end());

    std::filesystem::remove_all(root);
}


TEST_CASE(telemetry_keeps_restored_deferred_truck_catalogue_queued_until_retry_commits_it)
{
    InputDevice input;
    Telemetry telemetry(
        input, std::string{}, std::make_shared<ManualTimeSource>());

    const std::string catalogue_path =
        TelemetryTestAccess::truck_knowledge_path(telemetry);
    CHECK(!catalogue_path.empty());
    if (catalogue_path.empty())
        return;

    const std::filesystem::path native_catalogue_path =
        native_path_from_utf8(catalogue_path);
    struct FileBackup
    {
        std::filesystem::path path;
        bool existed = false;
        std::string contents;

        explicit FileBackup(std::filesystem::path value)
            : path(std::move(value))
        {
            std::ifstream input(path, std::ios::in | std::ios::binary);
            if (input.is_open())
            {
                existed = true;
                contents.assign(
                    std::istreambuf_iterator<char>(input),
                    std::istreambuf_iterator<char>());
            }
        }

        ~FileBackup()
        {
            if (existed)
            {
                std::ofstream output(
                    path, std::ios::out | std::ios::trunc | std::ios::binary);
                output.write(
                    contents.data(),
                    static_cast<std::streamsize>(contents.size()));
            }
            else
            {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
        }
    } backup(native_catalogue_path);

    std::error_code cleanup_error;
    std::filesystem::remove(native_catalogue_path, cleanup_error);
    CHECK(!std::filesystem::exists(native_catalogue_path));

    TruckKnowledgeCatalog source_catalogue;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "deferred-catalogue-recovery";
    descriptor.brand = "Recovery";
    descriptor.name = "Deferred Snapshot";
    descriptor.forward_gears = 3;
    descriptor.differential_ratio = 3.10f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {3.0f, 1.8f, 1.0f};
    const std::size_t card = source_catalogue.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());
    CHECK(source_catalogue.record_valid_driving(card, 42.0, 7));

    std::ostringstream deferred_snapshot;
    CHECK(source_catalogue.save_to_stream(deferred_snapshot));
    const std::string serialized = deferred_snapshot.str();
    CHECK(!serialized.empty());

    TelemetryTestAccess::queue_pending_snapshot(
        telemetry, catalogue_path, serialized);
    CHECK_EQ(TelemetryTestAccess::pending_snapshot_count(telemetry), 1u);

    TelemetryTestAccess::load_truck_knowledge_catalog(telemetry);
    CHECK_EQ(TelemetryTestAccess::pending_snapshot_count(telemetry), 1u);

    const std::vector<TruckKnowledgeCard> restored_cards =
        TelemetryTestAccess::truck_cards(telemetry);
    CHECK_EQ(restored_cards.size(), 1u);
    if (!restored_cards.empty())
        CHECK_EQ(
            restored_cards.front().descriptor.identity,
            descriptor.identity);

    // The pending snapshot is cleared only after the atomic retry commits it.
    TelemetryTestAccess::retry_pending_persistence_saves(telemetry, true);
    CHECK_EQ(TelemetryTestAccess::pending_snapshot_count(telemetry), 0u);
    CHECK(std::filesystem::exists(native_catalogue_path));

    PersistenceStore reader;
    std::string on_disk;
    CHECK(reader.read_file(catalogue_path, on_disk));
    CHECK_EQ(on_disk, serialized);
}


TEST_CASE(telemetry_loads_compatible_donor_profile_without_merging_local_learning)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    const std::string module_path = TelemetryTestAccess::module_path();
    CHECK(!module_path.empty());
    if (module_path.empty())
        return;

    TruckKnowledgeDescriptor donor_descriptor;
    donor_descriptor.identity = "cross-prior-donor-8speed";
    donor_descriptor.brand = "Donor";
    donor_descriptor.name = "Eight Speed";
    donor_descriptor.forward_gears = 8;
    donor_descriptor.differential_ratio = 3.20f;
    donor_descriptor.rpm_limit = 2300.0f;
    donor_descriptor.forward_ratios =
        {4.0f, 3.0f, 2.4f, 1.9f, 1.55f, 1.25f, 1.0f, 0.82f};

    TruckKnowledgeDescriptor recipient_descriptor = donor_descriptor;
    recipient_descriptor.identity = "cross-prior-recipient-8speed";
    recipient_descriptor.brand = "Recipient";
    recipient_descriptor.name = "Eight Speed Variant";
    recipient_descriptor.forward_ratios[0] *= 1.005f;

    const std::string donor_profile_key = learning_profile_key(
        donor_descriptor.identity, donor_descriptor.forward_gears,
        donor_descriptor.differential_ratio, donor_descriptor.forward_ratios);
    const std::string recipient_profile_key = learning_profile_key(
        recipient_descriptor.identity, recipient_descriptor.forward_gears,
        recipient_descriptor.differential_ratio, recipient_descriptor.forward_ratios);
    const std::string donor_learning_path =
        learning_path_from_module_path(donor_profile_key, module_path);
    const std::string recipient_learning_path =
        learning_path_from_module_path(recipient_profile_key, module_path);
    const std::string catalogue_path =
        truck_knowledge_path_from_module_path(module_path);

    struct FileBackup
    {
        std::string path;
        bool existed = false;
        std::string contents;

        explicit FileBackup(std::string value) : path(std::move(value))
        {
            std::ifstream input(path, std::ios::in | std::ios::binary);
            if (input.is_open())
            {
                existed = true;
                contents.assign(
                    std::istreambuf_iterator<char>(input),
                    std::istreambuf_iterator<char>());
            }
        }

        void restore() const
        {
            if (existed)
            {
                std::ofstream output(
                    path, std::ios::out | std::ios::trunc | std::ios::binary);
                output.write(
                    contents.data(),
                    static_cast<std::streamsize>(contents.size()));
            }
            else
            {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
        }
    };

    FileBackup catalogue_backup(catalogue_path);
    FileBackup donor_backup(donor_learning_path);
    FileBackup recipient_backup(recipient_learning_path);

    // Seed one fully trained donor card with enough quality samples to qualify
    // for matching. Vehicle-specific wheel calibration must remain donor-only.
    TruckKnowledgeCatalog catalogue;
    const std::size_t donor_card = catalogue.upsert(donor_descriptor);
    CHECK(donor_card != TruckKnowledgeCatalog::invalid_index());
    CHECK(catalogue.record_valid_driving(donor_card, 300.0, 30));
    for (int sample = 0; sample < 16; ++sample)
    {
        CHECK(catalogue.record_gear_observation(
            donor_card, 1, 20000.0f, 0.65f, 1450.0f, 20.0f, 0.65f, 2.0f));
        CHECK(catalogue.record_gear_observation(
            donor_card, 2, 20000.0f, 0.55f, 1200.0f, 20.0f, 0.65f, 2.0f));
        CHECK(catalogue.record_gear_observation(
            donor_card, 3, 20000.0f, 0.45f, 1050.0f, 20.0f, 0.65f, 2.0f));
        CHECK(catalogue.record_gear_observation(
            donor_card, 4, 20000.0f, 0.35f, 900.0f, 20.0f, 0.65f, 2.0f));
    }
    CHECK(catalogue.record_wheel_radius(donor_card, 0.62f, 20));
    const std::uint64_t now_unix = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::seconds>(
            clock->wall_now().time_since_epoch()).count());
    catalogue.cards()[donor_card].last_used_unix_seconds = now_unix - 3600ULL;
    std::ostringstream catalogue_snapshot;
    CHECK(catalogue.save_to_stream(catalogue_snapshot));

    // Seed a separate donor adaptive file containing shift-outcome buckets
    // for the same gear/load/trend context. It remains on disk and unmodified.
    AdaptiveLearner donor_learner;
    donor_learner.set_time_source(clock);
    AdaptiveLearner::ShiftContext shift_context;
    shift_context.rpm_before = 1600.0f;
    shift_context.grade_percent = 2.0f;
    shift_context.cruise_target_mps = 22.0f;
    for (int sample = 0; sample < 5; ++sample)
    {
        donor_learner.start_observation(
            5, 6, 20.0f, 0.50f, 0.0f, 20000.0f, shift_context);
        donor_learner.finish_observation(
            19.95f, 1300.0f, false, false, {}, 2300.0f);
    }
    CHECK_EQ(donor_learner.total_observations(), 5u);
    std::ostringstream donor_snapshot;
    CHECK(donor_learner.save_to_stream(donor_snapshot));

    {
        std::ofstream output(
            catalogue_path, std::ios::out | std::ios::trunc | std::ios::binary);
        output << catalogue_snapshot.str();
        CHECK(output.good());
    }
    {
        std::ofstream output(
            donor_learning_path, std::ios::out | std::ios::trunc | std::ios::binary);
        output << donor_snapshot.str();
        CHECK(output.good());
    }
    // Ensure the destination has no stale exact-profile file that could mask
    // the borrowed prior or count donor observations as local facts.
    {
        std::error_code error;
        std::filesystem::remove(recipient_learning_path, error);
    }

    {
        TelemetryIntegrationFixture fixture({}, {}, clock);
        CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

        scs_named_value_t attributes[16]{};
        attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_brand;
        attributes[0].value.type = SCS_VALUE_TYPE_string;
        attributes[0].value.value_string.value = "Recipient";
        attributes[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_name;
        attributes[1].value.type = SCS_VALUE_TYPE_string;
        attributes[1].value.value_string.value = "Eight Speed Variant";
        attributes[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_id;
        attributes[2].value.type = SCS_VALUE_TYPE_string;
        attributes[2].value.value_string.value =
            recipient_descriptor.identity.c_str();
        attributes[3].name =
            SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count;
        attributes[3].value.type = SCS_VALUE_TYPE_u32;
        attributes[3].value.value_u32.value = 8;
        attributes[4].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_rpm_limit;
        attributes[4].value.type = SCS_VALUE_TYPE_float;
        attributes[4].value.value_float.value = 2300.0f;
        attributes[5].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_differential_ratio;
        attributes[5].value.type = SCS_VALUE_TYPE_float;
        attributes[5].value.value_float.value = 3.20f;
        for (std::size_t gear = 0; gear < recipient_descriptor.forward_ratios.size(); ++gear)
        {
            attributes[6 + gear].name =
                SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_ratio;
            attributes[6 + gear].index = static_cast<scs_u32_t>(gear);
            attributes[6 + gear].value.type = SCS_VALUE_TYPE_float;
            attributes[6 + gear].value.value_float.value =
                recipient_descriptor.forward_ratios[gear];
        }
        attributes[14].name = nullptr;

        scs_telemetry_configuration_t configuration{};
        configuration.id = SCS_TELEMETRY_CONFIG_truck;
        configuration.attributes = attributes;
        CHECK(fixture.host.emit_configuration(configuration));
        CHECK(!fixture.telemetry.truck_configuration_incomplete());

        CHECK(TelemetryTestAccess::borrowed_has_data(fixture.telemetry));
        CHECK_EQ(TelemetryTestAccess::borrowed_observations(fixture.telemetry), 5u);
        CHECK_EQ(TelemetryTestAccess::local_shift_observations(fixture.telemetry), 0u);
        CHECK(!TelemetryTestAccess::local_recommendations_enabled(fixture.telemetry));

        const TruckKnowledgeCard destination =
            TelemetryTestAccess::active_truck_card(fixture.telemetry);
        CHECK_EQ(destination.descriptor.identity, recipient_descriptor.identity);
        CHECK_EQ(
            destination.borrowed_source_identity, donor_descriptor.identity);
        CHECK(destination.borrowed_similarity_score > 0.0f);
        CHECK(destination.borrowed_similarity_score < 0.10f);
        CHECK(destination.borrowed_confidence >= 0.50f);
        CHECK_EQ(destination.borrowed_evidence_timestamp_unix_seconds, now_unix - 3600ULL);
        CHECK_EQ(destination.borrowed_evidence_age_seconds, 3600ULL);
        CHECK_EQ(destination.valid_driving_seconds, 0u);
        CHECK_EQ(destination.accepted_observations, 0u);
        CHECK(!destination.warmup_complete);
        CHECK_EQ(destination.wheel_radius_samples, 0u);

        const auto cards = TelemetryTestAccess::truck_cards(fixture.telemetry);
        const auto donor = std::find_if(
            cards.begin(), cards.end(),
            [&donor_descriptor](const TruckKnowledgeCard& card)
            {
                return card.descriptor.identity == donor_descriptor.identity;
            });
        CHECK(donor != cards.end());
        if (donor != cards.end())
        {
            CHECK_EQ(donor->wheel_radius_samples, 20u);
            CHECK_NEAR(donor->calibrated_wheel_radius, 0.62f, 0.0001f);
            CHECK_EQ(donor->valid_driving_seconds, 300u);
            CHECK_EQ(donor->accepted_observations, 30u);
            std::uint64_t donor_gear_samples = 0;
            for (const auto& gear : donor->gear_performance)
                for (const auto& load : gear)
                    for (const auto& grade : load)
                        donor_gear_samples += grade.samples;
            CHECK_EQ(donor_gear_samples, 64u);
        }
    }

    // Telemetry shutdown may save the destination card; restore every file so
    // the integration test leaves the developer's game/plugin directory intact.
    recipient_backup.restore();
    donor_backup.restore();
    catalogue_backup.restore();
}

TEST_CASE(telemetry_truck_swap_resets_optional_channel_freshness_until_new_samples_arrive)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    TelemetryIntegrationFixture fixture({}, {}, clock);
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    const auto send_truck_configuration =
        [&fixture](const char* truck_id, const char* brand, const char* name)
        {
            scs_named_value_t attributes[5]{};
            attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_brand;
            attributes[0].value.type = SCS_VALUE_TYPE_string;
            attributes[0].value.value_string.value = brand;
            attributes[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_name;
            attributes[1].value.type = SCS_VALUE_TYPE_string;
            attributes[1].value.value_string.value = name;
            attributes[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_id;
            attributes[2].value.type = SCS_VALUE_TYPE_string;
            attributes[2].value.value_string.value = truck_id;
            attributes[3].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count;
            attributes[3].value.type = SCS_VALUE_TYPE_u32;
            attributes[3].value.value_u32.value = 12;
            attributes[4].name = nullptr;

            scs_telemetry_configuration_t configuration{};
            configuration.id = SCS_TELEMETRY_CONFIG_truck;
            configuration.attributes = attributes;
            CHECK(fixture.host.emit_configuration(configuration));
            CHECK(!fixture.telemetry.truck_configuration_incomplete());
        };

    send_truck_configuration("truck-a", "Brand A", "Truck A");

    scs_value_dplacement_t placement{};
    constexpr float TWO_PI = 6.28318530718f;
    placement.orientation.pitch = std::atan(0.10f) / TWO_PI;
    CHECK(fixture.host.emit_dplacement("truck.world.placement", placement));
    CHECK(fixture.host.emit_bool("truck.brake.motor", true));
    CHECK(fixture.host.emit_u32("truck.brake.retarder", 3));
    CHECK(fixture.host.emit_float("truck.navigation.speed.limit", 22.0f));
    CHECK(fixture.host.emit_float("truck.fuel.amount", 875.0f));

    const auto populated_timestamps =
        TelemetryTestAccess::channel_timestamps(fixture.telemetry);
    CHECK(std::all_of(
        populated_timestamps.begin(), populated_timestamps.end(),
        [](std::int64_t stamp) { return stamp > 0; }));
    const PowertrainContext populated = TelemetryTestAccess::context(fixture.telemetry);
    CHECK(populated.motor_brake_active);
    CHECK_EQ(populated.retarder_level, 3);
    CHECK_NEAR(populated.speed_limit_mps, 22.0f, 0.001f);
    CHECK(populated.grade_percent > 0.0f);
    CHECK_NEAR(TelemetryTestAccess::fuel(fixture.telemetry), 875.0f, 0.001f);

    // Advance the clock so a subsequent event is observably newer than the
    // old truck's samples, then simulate a confirmed truck-identity change.
    clock->advance(std::chrono::seconds(1));
    send_truck_configuration("truck-b", "Brand B", "Truck B");

    const auto cleared_timestamps =
        TelemetryTestAccess::channel_timestamps(fixture.telemetry);
    CHECK(std::all_of(
        cleared_timestamps.begin(), cleared_timestamps.end(),
        [](std::int64_t stamp) { return stamp == 0; }));
    const PowertrainContext cleared = TelemetryTestAccess::context(fixture.telemetry);
    CHECK(!cleared.motor_brake_active);
    CHECK_EQ(cleared.retarder_level, 0);
    CHECK_NEAR(cleared.speed_limit_mps, 0.0f, 0.001f);
    CHECK_NEAR(cleared.grade_percent, 0.0f, 0.001f);
    CHECK_NEAR(TelemetryTestAccess::fuel(fixture.telemetry), -1.0f, 0.001f);

    // A previous truck's samples can no longer be considered fresh. Fresh
    // events from the new truck establish new timestamps and values.
    placement.orientation.pitch = 0.0f;
    CHECK(fixture.host.emit_dplacement("truck.world.placement", placement));
    CHECK(fixture.host.emit_bool("truck.brake.motor", false));
    CHECK(fixture.host.emit_u32("truck.brake.retarder", 1));
    CHECK(fixture.host.emit_float("truck.navigation.speed.limit", 18.0f));
    CHECK(fixture.host.emit_float("truck.fuel.amount", 860.0f));

    const auto refreshed_timestamps =
        TelemetryTestAccess::channel_timestamps(fixture.telemetry);
    CHECK(std::all_of(
        refreshed_timestamps.begin(), refreshed_timestamps.end(),
        [](std::int64_t stamp) { return stamp > 0; }));
    const PowertrainContext refreshed = TelemetryTestAccess::context(fixture.telemetry);
    CHECK(!refreshed.motor_brake_active);
    CHECK_EQ(refreshed.retarder_level, 1);
    CHECK_NEAR(refreshed.speed_limit_mps, 18.0f, 0.001f);
    CHECK_NEAR(refreshed.grade_percent, 0.0f, 0.001f);
    CHECK_NEAR(TelemetryTestAccess::fuel(fixture.telemetry), 860.0f, 0.001f);
}

TEST_CASE(telemetry_incomplete_truck_configuration_pauses_control_until_identity_and_gear_count_arrive)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    scs_telemetry_configuration_t incomplete_configuration{};
    incomplete_configuration.id = SCS_TELEMETRY_CONFIG_truck;
    incomplete_configuration.attributes = nullptr;
    CHECK(fixture.host.emit_configuration(incomplete_configuration));
    CHECK(fixture.telemetry.truck_configuration_incomplete());

    // Fresh telemetry must not permit automatic commands until identity and
    // a real forward-gear count arrive.
    for (int i = 0; i < 8; ++i)
    {
        fixture.emit_required_samples(1500.0f, 20.0f, 1.0f, 1.0f, 0.0f, 5, 0.0f);
        CHECK(fixture.host.emit_frame_end());
    }
    CHECK(fixture.telemetry.truck_configuration_incomplete());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    scs_named_value_t valid_attributes[4]{};
    valid_attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_brand;
    valid_attributes[0].value.type = SCS_VALUE_TYPE_string;
    valid_attributes[0].value.value_string.value = "Mercedes-Benz";
    valid_attributes[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_name;
    valid_attributes[1].value.type = SCS_VALUE_TYPE_string;
    valid_attributes[1].value.value_string.value = "New Actros";
    valid_attributes[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count;
    valid_attributes[2].value.type = SCS_VALUE_TYPE_u32;
    valid_attributes[2].value.value_u32.value = 12;
    valid_attributes[3].name = nullptr;
    scs_telemetry_configuration_t valid_configuration{};
    valid_configuration.id = SCS_TELEMETRY_CONFIG_truck;
    valid_configuration.attributes = valid_attributes;
    CHECK(fixture.host.emit_configuration(valid_configuration));
    CHECK(!fixture.telemetry.truck_configuration_incomplete());
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message)
        {
            return message.find("valid ratios 0/12") != std::string::npos &&
                   message.find("contiguous from gear 1: 0/12") != std::string::npos;
        }));
}

TEST_CASE(telemetry_preserves_the_gear_selected_while_engine_is_off)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    TelemetryIntegrationFixture fixture({}, {}, clock);
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    // Complete truck metadata so the normal control path is allowed to run.
    scs_named_value_t truck_attributes[4]{};
    truck_attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_brand;
    truck_attributes[0].value.type = SCS_VALUE_TYPE_string;
    truck_attributes[0].value.value_string.value = "Mercedes-Benz";
    truck_attributes[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_name;
    truck_attributes[1].value.type = SCS_VALUE_TYPE_string;
    truck_attributes[1].value.value_string.value = "New Actros";
    truck_attributes[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count;
    truck_attributes[2].value.type = SCS_VALUE_TYPE_u32;
    truck_attributes[2].value.value_u32.value = 12;
    truck_attributes[3].name = nullptr;
    scs_telemetry_configuration_t truck_configuration{};
    truck_configuration.id = SCS_TELEMETRY_CONFIG_truck;
    truck_configuration.attributes = truck_attributes;
    CHECK(fixture.host.emit_configuration(truck_configuration));
    CHECK(!fixture.telemetry.truck_configuration_incomplete());

    // The driver selects third gear before starting the engine.
    fixture.emit_required_samples(
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Simulate the game reporting first gear as the engine starts. EcoDrive
    // must use the previously captured third-gear selection, not config default 1.
    clock->advance(std::chrono::milliseconds(100));
    fixture.emit_required_samples(
        900.0f, 0.8f, 0.0f, 0.0f, 0.0f, 1, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);

    // Release the first gear-up pulse, then acknowledge the move to second.
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    clock->advance(std::chrono::milliseconds(16));
    fixture.emit_required_samples(
        900.0f, 0.9f, 0.0f, 0.0f, 0.0f, 2, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // The second step is only sent after telemetry acknowledges second gear.
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    // The game confirms the requested third startup gear. From this point on,
    // the engine-off selection must no longer control traffic-stop behaviour.
    clock->advance(std::chrono::milliseconds(16));
    fixture.emit_required_samples(
        900.0f, 1.0f, 0.0f, 0.0f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Later the driver stops in Neutral, then the game reports seventh gear
    // for the next launch. The session launch preference must still be third.
    for (int i = 0; i < 7; ++i)
    {
        clock->advance(std::chrono::milliseconds(16));
        fixture.emit_required_samples(
            900.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0.0f);
        CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
        CHECK(fixture.host.emit_frame_end());
    }

    // Wait for the normal stable-standstill debounce while the game reports 7th.
    for (int i = 0; i < 7; ++i)
    {
        clock->advance(std::chrono::milliseconds(16));
        fixture.emit_required_samples(
            900.0f, 0.0f, 0.0f, 0.0f, 0.0f, 7, 0.0f);
        CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
        CHECK(fixture.host.emit_frame_end());
    }
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 0);

    // The engine is turned off at the red light, but the game still reports
    // 7th. That unchanged gear is not a new launch selection and must not
    // overwrite the original 3rd-gear session preference.
    clock->advance(std::chrono::milliseconds(16));
    fixture.emit_required_samples(
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 7, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // Restart without changing the engine-off gear. The next launch should
    // still work toward 3rd, not preserve the tall 7th-gear readback.
    clock->advance(std::chrono::milliseconds(100));
    fixture.emit_required_samples(
        900.0f, 0.0f, 0.0f, 0.0f, 0.0f, 7, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(telemetry_snapshot_includes_clutch_pedal_cruise_and_optional_brake_channels)
{
    const auto config_path =
        std::filesystem::temp_directory_path() /
        "ecodrive_telemetry_snapshot_controls.cfg";
    {
        std::ofstream config_file(config_path);
        config_file << "logging_level=verbose\n";
    }

    {
        TelemetryIntegrationFixture fixture({}, config_path.string());
        CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
        CHECK(fixture.host.emit_float("truck.cruise_control", 18.0f));
        CHECK(fixture.host.emit_float("truck.fuel.amount", 1000.0f));
        CHECK(fixture.host.emit_float("truck.input.clutch", 0.75f));
        const scs_value_fvector_t acceleration{0.0f, 0.0f, 1.25f};

        for (int i = 0; i < 300; ++i)
        {
            CHECK(fixture.host.emit_fvector("truck.local.acceleration.linear", acceleration));
            fixture.emit_required_samples(
                1200.0f, 18.0f, 0.30f, 0.50f, 0.0f, 6, 0.0f);
            CHECK(fixture.host.emit_float("truck.fuel.amount", 1000.0f));
            CHECK(fixture.host.emit_frame_end());
        }

        CHECK_EQ(
            std::count_if(
                fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
                [](const std::string& value)
                {
                    return value.find("EcoDrive telemetry:") != std::string::npos;
                }),
            1);

        const auto snapshot = std::find_if(
            fixture.host.log_messages.begin(),
            fixture.host.log_messages.end(),
            [](const std::string& value)
            {
                return value.find("EcoDrive telemetry:") != std::string::npos;
            });
        CHECK(snapshot != fixture.host.log_messages.end());
        if (snapshot != fixture.host.log_messages.end())
        {
            CHECK(snapshot->find("AccelForward -1.250 m/s2") != std::string::npos);
            CHECK(snapshot->find("PedalThrottle 0.50") != std::string::npos);
            CHECK(snapshot->find("Clutch 0.00") != std::string::npos);
            CHECK(snapshot->find("InputClutch 0.75") != std::string::npos);
            CHECK(snapshot->find("CruiseTarget 18.00 m/s") != std::string::npos);
            CHECK(snapshot->find("MotorBrake OFF") != std::string::npos);
            CHECK(snapshot->find("Retarder 0") != std::string::npos);
            CHECK(snapshot->find("FuelAmount 1000.00 L") != std::string::npos);
            CHECK(snapshot->find("FuelMinuteSamples 1") != std::string::npos);
            CHECK(snapshot->find("FuelMinuteDelta 0.0000 L") != std::string::npos);
            CHECK(snapshot->find("TripFuel 0.000 L") != std::string::npos);
        }

        CHECK(fixture.host.emit_fvector("truck.local.acceleration.linear", acceleration));
        fixture.emit_required_samples(1200.0f, 18.0f, 0.30f, 0.50f, 0.0f, 7, 0.0f);
        CHECK(fixture.host.emit_frame_end());
        CHECK(std::any_of(
            fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
            [](const std::string& value)
            {
                return value.find("EcoDrive shift observation: 6->7") != std::string::npos &&
                       value.find("accel -1.250 m/s2") != std::string::npos;
            }));
    }

    std::filesystem::remove(config_path);
}

TEST_CASE(local_scale_channel_registration_and_readback)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    const auto channel = std::find_if(
        fixture.host.channels.begin(), fixture.host.channels.end(),
        [](const FakeSCSChannelSubscription& entry)
        {
            return entry.name == "local.scale";
        });
    CHECK(channel != fixture.host.channels.end());
    if (channel != fixture.host.channels.end())
        CHECK_EQ(channel->type, SCS_VALUE_TYPE_float);
    CHECK(fixture.host.emit_float("local.scale", 18.0f));
    CHECK_NEAR(TelemetryTestAccess::map_scale(fixture.telemetry), 18.0f, 0.001f);
}

TEST_CASE(retarder_channel_registration_availability_is_explicit)
{
    {
        TelemetryIntegrationFixture fixture;
        CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
        CHECK(fixture.telemetry.retarder_channel_available());
        const auto retarder_channel = std::find_if(
            fixture.host.channels.begin(), fixture.host.channels.end(),
            [](const FakeSCSChannelSubscription& channel)
            {
                return channel.name == "truck.brake.retarder";
            });
        CHECK(retarder_channel != fixture.host.channels.end());
        if (retarder_channel != fixture.host.channels.end())
            CHECK_EQ(retarder_channel->type, SCS_VALUE_TYPE_u32);
        const auto speed_limit_channel = std::find_if(
            fixture.host.channels.begin(), fixture.host.channels.end(),
            [](const FakeSCSChannelSubscription& candidate)
            {
                return candidate.name == "truck.navigation.speed.limit";
            });
        CHECK(speed_limit_channel != fixture.host.channels.end());
        if (speed_limit_channel != fixture.host.channels.end())
        {
            CHECK_EQ(speed_limit_channel->type, SCS_VALUE_TYPE_float);
            CHECK_EQ(
                speed_limit_channel->flags,
                SCS_TELEMETRY_CHANNEL_FLAG_each_frame);
        }
        CHECK(fixture.host.emit_u32("truck.brake.retarder", 3u));
        CHECK_EQ(TelemetryTestAccess::context(fixture.telemetry).retarder_level, 3);
    }
    {
        TelemetryIntegrationFixture fixture("truck.brake.retarder");
        CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
        CHECK(!fixture.telemetry.retarder_channel_available());
        CHECK(std::any_of(
            fixture.host.log_messages.begin(),
            fixture.host.log_messages.end(),
            [](const std::string& message)
            {
                return message.find("retarder telemetry unavailable") != std::string::npos;
            }));
    }
}

TEST_CASE(plugin_api_initialization_failure_cleanup_shutdown_and_reinitialization)
{
    FakeSCSHost host;
    FakeSCSInputHost input_host;
    g_fake_scs_host = &host;
    g_fake_scs_input_host = &input_host;

    scs_input_init_params_v100_t input_params{};
    input_params.common.game_name = "Euro Truck Simulator 2";
    input_params.common.game_id = "eurotrucks2";
    input_params.common.game_version = 1;
    input_params.common.log = fake_input_host_log;
    input_params.register_device = fake_input_register_device;

    // Input registration failure must not latch the device as registered;
    // a later successful SCS init can retry on the same plugin object.
    input_host.registration_result = SCS_RESULT_not_now;
    CHECK_EQ(
        scs_input_init(SCS_INPUT_VERSION_1_00, &input_params),
        SCS_RESULT_not_now);
    CHECK(!input_host.registered);
    input_host.registration_result = SCS_RESULT_ok;
    CHECK_EQ(
        scs_input_init(SCS_INPUT_VERSION_1_00, &input_params),
        SCS_RESULT_ok);
    CHECK(input_host.registered);
    input_host.set_active(true);

    scs_telemetry_init_params_v100_t telemetry_params{};
    telemetry_params.common.game_name = "Euro Truck Simulator 2";
    telemetry_params.common.game_id = "eurotrucks2";
    telemetry_params.common.game_version = 1;
    telemetry_params.common.log = fake_host_log;
    telemetry_params.register_for_channel = fake_host_register_channel;
    telemetry_params.unregister_from_channel = fake_host_unregister_channel;
    telemetry_params.register_for_event = fake_host_register_event;
    telemetry_params.unregister_from_event = fake_host_unregister_event;

    // Required channel failure after several successful registrations must
    // roll them all back, clear the telemetry logger, and allow retry.
    host.fail_channel_name = "truck.input.brake";
    CHECK_EQ(
        scs_telemetry_init(SCS_TELEMETRY_VERSION_1_00, &telemetry_params),
        SCS_RESULT_unsupported_type);
    CHECK(host.channels.empty());
    CHECK(host.events.empty());
    scs_telemetry_shutdown();
    scs_telemetry_shutdown();

    host.fail_channel_name.clear();
    CHECK_EQ(
        scs_telemetry_init(SCS_TELEMETRY_VERSION_1_00, &telemetry_params),
        SCS_RESULT_ok);
    CHECK_EQ(host.channels.size(), 16u);
    CHECK_EQ(host.events.size(), 2u);
    CHECK_EQ(
        scs_telemetry_init(SCS_TELEMETRY_VERSION_1_00, &telemetry_params),
        SCS_RESULT_already_registered);
    CHECK_EQ(host.channels.size(), 16u);
    CHECK_EQ(host.events.size(), 2u);

    const auto emit_required = [&host](
        float rpm, float speed, float effective_throttle,
        float driver_throttle, float brake, int gear, float clutch)
    {
        CHECK(host.emit_float("truck.engine.rpm", rpm));
        CHECK(host.emit_float("truck.speed", speed));
        CHECK(host.emit_float("truck.effective.throttle", effective_throttle));
        CHECK(host.emit_float("truck.input.throttle", driver_throttle));
        CHECK(host.emit_float("truck.input.brake", brake));
        CHECK(host.emit_s32("truck.engine.gear", gear));
        CHECK(host.emit_float("truck.effective.clutch", clutch));
    };

    // Exercise the first session, then shut down both SCS APIs. The input
    // callback must no longer deliver work after its API shutdown.
    emit_required(1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(host.emit_float("truck.cruise_control", 0.0f));
    CHECK(host.emit_frame_end());
    scs_input_event_t event{};
    CHECK_EQ(
        input_host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        input_host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    scs_telemetry_shutdown();
    const std::size_t telemetry_logs_after_shutdown = host.log_messages.size();
    scs_telemetry_shutdown();
    CHECK(host.channels.empty());
    CHECK(host.events.empty());
    scs_input_shutdown();
    CHECK_EQ(host.log_messages.size(), telemetry_logs_after_shutdown);
    const std::size_t input_logs_after_shutdown = input_host.log_messages.size();
    scs_input_shutdown();
    scs_telemetry_shutdown();
    CHECK_EQ(host.log_messages.size(), telemetry_logs_after_shutdown);
    CHECK_EQ(input_host.log_messages.size(), input_logs_after_shutdown);
    CHECK_EQ(
        input_host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Reinitialization must not reuse the previous session's fresh timestamps
    // or throttle request. The first frame without new channel samples must
    // pause instead of issuing a gear shift based on old data.
    input_host.registered = false;
    CHECK_EQ(
        scs_telemetry_init(SCS_TELEMETRY_VERSION_1_00, &telemetry_params),
        SCS_RESULT_ok);

    // Telemetry can initialize before the input API. Until the input device
    // becomes active, frame-end callbacks must pause without queueing work.
    CHECK(host.emit_frame_end());
    CHECK(!input_host.registered);
    CHECK_EQ(
        scs_input_init(SCS_INPUT_VERSION_1_00, &input_params),
        SCS_RESULT_ok);
    input_host.set_active(true);
    CHECK(host.emit_frame_end());
    CHECK_EQ(
        input_host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(std::any_of(
        host.log_messages.begin(), host.log_messages.end(),
        [](const std::string& message) {
            return message.find("required telemetry is missing or stale") != std::string::npos;
        }));

    // Fresh idle samples establish a new baseline without issuing a shift.
    emit_required(1000.0f, 0.1f, 0.0f, 0.0f, 0.0f, 0, 0.0f);
    CHECK(host.emit_float("truck.cruise_control", 0.0f));
    CHECK(host.emit_frame_end());
    CHECK_EQ(
        input_host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Exercise the reverse shutdown order too. Once the input API is shut
    // down, telemetry shutdown must not call its old logger.
    scs_input_shutdown();
    const std::size_t input_logs_after_reverse_shutdown = input_host.log_messages.size();
    scs_telemetry_shutdown();
    CHECK_EQ(input_host.log_messages.size(), input_logs_after_reverse_shutdown);
    CHECK(host.channels.empty());
    CHECK(host.events.empty());
    const std::size_t final_telemetry_log_count = host.log_messages.size();
    const std::size_t final_input_log_count = input_host.log_messages.size();
    scs_input_shutdown();
    scs_telemetry_shutdown();
    CHECK_EQ(host.log_messages.size(), final_telemetry_log_count);
    CHECK_EQ(input_host.log_messages.size(), final_input_log_count);
    g_fake_scs_host = nullptr;
    g_fake_scs_input_host = nullptr;
}

// -----------------------------------------------------------------------------
// Configuration defaults, parsing, precedence and validation.
// -----------------------------------------------------------------------------


TEST_CASE(effective_grade_context_requires_enabled_and_fresh_pitch)
{
    CHECK_NEAR(effective_grade_percent(false, true, 8.0f), 0.0f, 0.001f);
    CHECK_NEAR(effective_grade_percent(true, false, 8.0f), 0.0f, 0.001f);
    CHECK_NEAR(effective_grade_percent(true, true, 8.0f), 8.0f, 0.001f);
    CHECK_NEAR(
        effective_grade_percent(
            true, true, std::numeric_limits<float>::quiet_NaN()),
        0.0f, 0.001f);
    CHECK_NEAR(effective_grade_percent(true, true, 40.0f), 25.0f, 0.001f);
}

TEST_CASE(disabled_grade_observations_use_the_neutral_truck_knowledge_band)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "grade-disabled-neutral-band";
    descriptor.forward_gears = 3;
    descriptor.differential_ratio = 3.0f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {3.0f, 2.0f, 1.4f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());

    const float grade_context = effective_grade_percent(false, true, 6.0f);
    CHECK_NEAR(grade_context, 0.0f, 0.001f);
    CHECK(catalog.record_gear_observation(
        card, 2, 20000.0f, 0.5f, 1200.0f, 20.0f, 0.70f,
        grade_context));

    const auto& gear = catalog.cards()[card].gear_performance[1][2];
    CHECK_EQ(gear[1].samples, 1u);
    CHECK_EQ(gear[0].samples, 0u);
    CHECK_EQ(gear[2].samples, 0u);
}

TEST_CASE(telemetry_grade_ema_uses_elapsed_time_not_sample_count)
{
    float at_60_hz = 0.0f;
    float at_30_hz = 0.0f;
    for (int i = 0; i < 60; ++i)
        at_60_hz = update_grade_ema(at_60_hz, 10.0f, 1.0f / 60.0f);
    for (int i = 0; i < 30; ++i)
        at_30_hz = update_grade_ema(at_30_hz, 10.0f, 1.0f / 30.0f);

    CHECK_NEAR(at_60_hz, at_30_hz, 0.0001f);
    CHECK(at_60_hz > 9.9f);
    CHECK_NEAR(update_grade_ema(4.0f, 10.0f, 0.0f), 4.0f, 0.0001f);
    CHECK_NEAR(
        update_grade_ema(0.0f, 10.0f, 5.0f),
        update_grade_ema(0.0f, 10.0f, 0.25f),
        0.0001f);
}

TEST_CASE(telemetry_grade_estimate_uses_world_pitch_and_ignores_invalid_samples)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    // Longitudinal acceleration is registered for performance learning,
    // but must not be mistaken for a grade measurement.
    CHECK(std::any_of(
        fixture.host.channels.begin(), fixture.host.channels.end(),
        [](const FakeSCSChannelSubscription& channel) {
            return channel.name == "truck.local.acceleration.linear";
        }));
    const scs_value_fvector_t acceleration{0.0f, 0.0f, -9.81f};
    CHECK(fixture.host.emit_fvector("truck.local.acceleration.linear", acceleration));
    CHECK_NEAR(fixture.telemetry.estimated_grade_percent(), 0.0f, 0.001f);

    scs_value_dplacement_t placement{};
    constexpr float TWO_PI = 6.28318530718f;
    placement.orientation.pitch = std::atan(0.10f) / TWO_PI; // 10% uphill.
    for (int i = 0; i < 60; ++i)
        CHECK(fixture.host.emit_dplacement("truck.world.placement", placement));
    const float uphill_grade = fixture.telemetry.estimated_grade_percent();
    CHECK(uphill_grade >= 0.0f && uphill_grade <= 10.0f);

    placement.orientation.pitch = std::atan(-0.05f) / TWO_PI; // 5% downhill.
    for (int i = 0; i < 60; ++i)
        CHECK(fixture.host.emit_dplacement("truck.world.placement", placement));
    const float downhill_grade = fixture.telemetry.estimated_grade_percent();
    CHECK(downhill_grade <= uphill_grade);
    CHECK(downhill_grade >= -5.0f);

    const float grade_before_invalid_sample = fixture.telemetry.estimated_grade_percent();
    placement.orientation.pitch = std::numeric_limits<float>::quiet_NaN();
    CHECK(fixture.host.emit_dplacement("truck.world.placement", placement));
    CHECK_NEAR(
        fixture.telemetry.estimated_grade_percent(),
        grade_before_invalid_sample,
        0.001f);

    placement.orientation.pitch = 0.20f; // Reject implausible near-vertical vehicle pitch.
    CHECK(fixture.host.emit_dplacement("truck.world.placement", placement));
    CHECK_NEAR(
        fixture.telemetry.estimated_grade_percent(),
        grade_before_invalid_sample,
        0.001f);
}


std::shared_ptr<ManualTimeSource> begin_multi_upshift_for_test(
    Shifter& shifter,
    InputDevice& input,
    const Config& config,
    CoastingController& coasting,
    AdaptiveLearner& learner)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    input.set_time_source(clock);
    shifter.set_time_source(clock);
    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, standard_powertrain());
    return clock;
}

void emit_burst_pulses_for_test(
    InputDevice& input,
    const std::shared_ptr<ManualTimeSource>& clock,
    unsigned steps)
{
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);

    for (unsigned step = 0; step < steps; ++step)
    {
        clock->advance(std::chrono::milliseconds(25));
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 1);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);
    }
}

TEST_CASE(telemetry_frame_end_orchestration_issues_automatic_shift_from_fresh_sdk_callbacks)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    CHECK_EQ(fixture.host.channels.size(), 16u);
    CHECK_EQ(fixture.host.events.size(), 2u);

    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);

    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
}


TEST_CASE(telemetry_loss_cancels_a_queued_shift_before_the_input_is_polled)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // The automatic shift is queued but not yet consumed by SCS.
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("required telemetry is missing or stale") != std::string::npos;
        }));
}

TEST_CASE(telemetry_loss_releases_held_controls_and_recovery_does_not_report_manual_override)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);

    // Advance to the next SCS input frame and release the gear-up pulse.
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    // Model an in-progress neutral-recovery clutch hold. Telemetry loss must
    // request its release as well as clearing the shifter/coasting state.
    fixture.input.set_clutch_hold(true);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);

    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    CHECK(fixture.host.emit_frame_end());

    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(!fixture.input.is_clutch_held());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The first recovered frame has a new gear and only a small speed change.
    // The old pending shift was reset, so that telemetry update must not be
    // misclassified as a manual override of an active plugin shift.
    fixture.emit_required_samples(
        1000.0f, 15.1f, 0.0f, 0.0f, 0.0f, 4, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    CHECK(std::none_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("manual override") != std::string::npos;
        }));
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}


TEST_CASE(telemetry_optional_driver_throttle_failure_keeps_automatic_shifting_available)
{
    TelemetryIntegrationFixture fixture("truck.input.throttle");
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    CHECK_EQ(fixture.host.channels.size(), 15u);

    // Effective throttle remains a fresh control input even though the
    // separate physical-pedal channel could not be registered.
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.0f, 0.0f, 3, 0.0f, false);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);

    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("driver-throttle telemetry unavailable or stale") != std::string::npos;
        }));
}

TEST_CASE(telemetry_optional_driver_throttle_failure_disables_cruise_sailing_only)
{
    TelemetryIntegrationFixture fixture("truck.input.throttle");
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    // Cruise is active and the vehicle is above its set speed with no
    // effective torque demand. Without the physical pedal channel, neutral
    // sailing must stay disabled rather than assume the driver is hands-off.
    for (int frame = 0; frame < 70; ++frame)
    {
        fixture.emit_required_samples(
            1000.0f, 20.0f, 0.0f, 0.0f, 0.0f, 5, 0.0f, false);
        if (frame == 0)
            CHECK(fixture.host.emit_float("truck.cruise_control", 18.0f));
        CHECK(fixture.host.emit_frame_end());
    }

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(telemetry_stale_optional_driver_throttle_does_not_pause_automatic_shifting)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    fixture.emit_required_samples(
        1000.0f, 15.0f, 0.0f, 0.0f, 0.0f, 3, 0.0f, true);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // Let only the optional physical-pedal sample age out. All six
    // control-critical channels are refreshed below.
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.0f, 0.0f, 3, 0.0f, false);
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("driver-throttle telemetry unavailable or stale") != std::string::npos;
        }));
}


TEST_CASE(telemetry_intermitent_driver_throttle_callback_uses_last_fresh_physical_sample)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    fixture.emit_required_samples(
        1000.0f, 15.0f, 0.0f, 0.65f, 0.0f, 3, 0.0f, true);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // A single missed per-frame physical-pedal callback does not immediately
    // invalidate the last positive pedal sample. It remains usable inside the 2s TTL.
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.0f, 0.0f, 3, 0.0f, false);
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);

    CHECK(std::none_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("driver-throttle telemetry unavailable or stale") != std::string::npos;
        }));
}

TEST_CASE(telemetry_initialization_logs_ats_game_identity_and_sequential_prerequisite)
{
    TelemetryIntegrationFixture fixture({}, {}, {}, "ats");
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    CHECK(std::any_of(
        fixture.host.log_messages.begin(),
        fixture.host.log_messages.end(),
        [](const std::string& message)
        {
            return message.find(
                "Game detected: American Truck Simulator (ats)") !=
                std::string::npos;
        }));
    CHECK(std::any_of(
        fixture.host.log_messages.begin(),
        fixture.host.log_messages.end(),
        [](const std::string& message)
        {
            return message.find(
                "ATS requires the game to start in Sequential mode") !=
                std::string::npos;
        }));
}

TEST_CASE(telemetry_missing_initial_clutch_sample_pauses_shifting_until_clutch_is_known)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    const auto clutch_channel = std::find_if(
        fixture.host.channels.begin(), fixture.host.channels.end(),
        [](const FakeSCSChannelSubscription& channel) {
            return channel.name == "truck.effective.clutch";
        });
    CHECK(clutch_channel != fixture.host.channels.end());
    if (clutch_channel != fixture.host.channels.end())
        CHECK((clutch_channel->flags & SCS_TELEMETRY_CHANNEL_FLAG_each_frame) != 0);

    // All other control-critical telemetry is fresh, and throttle requests a
    // shift. Without a clutch sample, EcoDrive must not assume the clutch is up.
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f, true, false);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Once a valid clutch sample arrives, the same fresh drivetrain samples
    // may safely resume automatic shifting.
    CHECK(fixture.host.emit_float("truck.effective.clutch", 0.0f));
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(telemetry_stale_clutch_sample_pauses_shifting_until_refreshed)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    fixture.emit_required_samples(
        1000.0f, 15.0f, 0.0f, 0.0f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // Let clutch telemetry expire while refreshing every other required
    // channel. A stale released-clutch value must not authorize a shift.
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f, true, false);
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    CHECK(fixture.host.emit_float("truck.effective.clutch", 0.0f));
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
}


TEST_CASE(telemetry_recovery_from_missing_samples_restarts_neutral_restore_once)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    scs_input_event_t event{};

    // In neutral with an explicit pedal request, restoration should hold the
    // clutch first and then issue one acknowledged gear-up step.
    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 0.0f);
    CHECK(fixture.host.emit_frame_end());

    // A fresh but still-released clutch sample must not authorize gear-up.
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 1.0f);
    CHECK(fixture.host.emit_frame_end());

    // A valid clutch readback does not bypass the ordinary restore settling
    // delay. Give that timer a real elapsed frame before expecting gear-up.
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 1.0f);
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Lose all required samples long enough for the two-second stale gate to
    // cancel the unfinished restore and release the held clutch.
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // When the same truck is still in neutral and required telemetry returns,
    // a fresh restore is allowed. It must remain a single sequence on later
    // frames while waiting for the game's gear acknowledgement.
    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 1.0f);
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    fixture.emit_required_samples(
        1200.0f, 0.0f, 0.5f, 0.5f, 0.0f, 0, 0.0f);
    CHECK(fixture.host.emit_frame_end());
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}
TEST_CASE(telemetry_live_config_reload_refreshes_takeoff_floor_only_while_stopped)
{
    const auto unique =
        std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() /
        ("ecodrive_telemetry_config_reload_" + std::to_string(unique));
    const std::filesystem::path path = directory / "ecodrive.cfg";
    std::filesystem::create_directories(directory);

    const auto write_config = [&path](const char* contents)
    {
        std::ofstream output(path, std::ios::out | std::ios::trunc);
        CHECK(output.is_open());
        output << contents;
        output.close();
        CHECK(output.good());
    };

    {
        write_config(
            "# initial takeoff settings\n"
            "takeoff_gear=3\n"
            "load_adaptive_shifting_enabled=false\n");

        TelemetryIntegrationFixture fixture({}, path.string());
        CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 3);
        CHECK(!fixture.telemetry.minimum_takeoff_gear_locked());

        // Also exercise the opposite callback order: truck metadata may arrive
        // before the job, and the later job callback must populate cargo.
        scs_named_value_t initial_truck_attributes[2]{};
        initial_truck_attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count;
        initial_truck_attributes[0].value.type = SCS_VALUE_TYPE_u32;
        initial_truck_attributes[0].value.value_u32.value = 12;
        initial_truck_attributes[1].name = nullptr;
        scs_telemetry_configuration_t initial_truck_configuration{};
        initial_truck_configuration.id = SCS_TELEMETRY_CONFIG_truck;
        initial_truck_configuration.attributes = initial_truck_attributes;
        CHECK(fixture.host.emit_configuration(initial_truck_configuration));

        scs_named_value_t cargo_attributes[2]{};
        cargo_attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_cargo_mass;
        cargo_attributes[0].value.type = SCS_VALUE_TYPE_float;
        cargo_attributes[0].value.value_float.value = 30000.0f;
        cargo_attributes[1].name = nullptr;
        scs_telemetry_configuration_t job_configuration{};
        job_configuration.id = SCS_TELEMETRY_CONFIG_job;
        job_configuration.attributes = cargo_attributes;
        CHECK(fixture.host.emit_configuration(job_configuration));
        CHECK(fixture.telemetry.has_active_job());
        CHECK_EQ(fixture.telemetry.active_cargo_mass_kg(), 30000.0f);

        // SCS can send a truck-configuration refresh after the active job
        // callback. It must refresh powertrain metadata without erasing cargo.
        scs_named_value_t truck_attributes[5]{};
        truck_attributes[0].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_brand;
        truck_attributes[0].value.type = SCS_VALUE_TYPE_string;
        truck_attributes[0].value.value_string.value = "Mercedes-Benz";
        truck_attributes[1].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_name;
        truck_attributes[1].value.type = SCS_VALUE_TYPE_string;
        truck_attributes[1].value.value_string.value = "New Actros";
        truck_attributes[2].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_id;
        truck_attributes[2].value.type = SCS_VALUE_TYPE_string;
        truck_attributes[2].value.value_string.value = "test_actros";
        truck_attributes[3].name = SCS_TELEMETRY_CONFIG_ATTRIBUTE_forward_gear_count;
        truck_attributes[3].value.type = SCS_VALUE_TYPE_u32;
        truck_attributes[3].value.value_u32.value = 12;
        truck_attributes[4].name = nullptr;
        scs_telemetry_configuration_t truck_configuration{};
        truck_configuration.id = SCS_TELEMETRY_CONFIG_truck;
        truck_configuration.attributes = truck_attributes;
        CHECK(fixture.host.emit_configuration(truck_configuration));
        CHECK(fixture.telemetry.has_active_job());
        CHECK_EQ(fixture.telemetry.active_cargo_mass_kg(), 30000.0f);

        // With adaptation disabled, the 30-tonne cargo does not override the
        // configured third-gear takeoff floor.
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 3);

        const auto emit_frame = [&fixture](float speed, int gear)
        {
            fixture.emit_required_samples(
                1100.0f, speed, 0.0f, 0.0f, 0.0f, gear, 0.0f);
            CHECK(fixture.host.emit_frame_end());
        };

        // Turn load adaptation on and raise the configured takeoff gear. The
        // heavy-cargo rule should take precedence and refresh the cached floor
        // to first gear while the truck is stopped.
        write_config(
            "# changed takeoff settings and enable heavy cargo adaptation\n"
            "takeoff_gear=4\n"
            "load_adaptive_shifting_enabled=true\n");
        emit_frame(0.0f, 1);
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 3);
        emit_frame(0.0f, 1);
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 1);
        CHECK(!fixture.telemetry.minimum_takeoff_gear_locked());
        
        // Driving locks the selected takeoff floor. A live config reload while
        // moving must not change it mid-drive.
        emit_frame(10.0f, 3);
        CHECK(fixture.telemetry.minimum_takeoff_gear_locked());
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 1);

        write_config(
            "# change the takeoff floor again and disable cargo adaptation\n"
            "takeoff_gear=5\n"
            "load_adaptive_shifting_enabled=false\n");
        emit_frame(10.0f, 3);
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 1);
        CHECK(fixture.telemetry.minimum_takeoff_gear_locked());
        emit_frame(10.0f, 3);
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 1);
        CHECK(fixture.telemetry.minimum_takeoff_gear_locked());

        // Returning to standstill unlocks and recalculates using the newly
        // loaded settings: fifth gear, no longer overridden by the cargo.
        emit_frame(0.0f, 3);
        CHECK_EQ(fixture.telemetry.minimum_takeoff_gear(), 5);
        CHECK(!fixture.telemetry.minimum_takeoff_gear_locked());

        // A subsequent empty job callback must clear the cached cargo rather
        // than carrying a previous delivery into the next job.
        scs_named_value_t empty_job_attributes[1]{};
        empty_job_attributes[0].name = nullptr;
        scs_telemetry_configuration_t empty_job_configuration{};
        empty_job_configuration.id = SCS_TELEMETRY_CONFIG_job;
        empty_job_configuration.attributes = empty_job_attributes;
        CHECK(fixture.host.emit_configuration(empty_job_configuration));
        CHECK(!fixture.telemetry.has_active_job());
        CHECK_EQ(fixture.telemetry.active_cargo_mass_kg(), 0.0f);
    }

    std::filesystem::remove_all(directory);
}

TEST_CASE(telemetry_frame_end_orchestration_pauses_shifting_when_required_channel_is_missing)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    // All required samples except the brake channel are current. Even with a
    // strong engine torque request, frame-end orchestration must stay idle.
    CHECK(fixture.host.emit_float("truck.engine.rpm", 1800.0f));
    CHECK(fixture.host.emit_float("truck.speed", 15.0f));
    CHECK(fixture.host.emit_float("truck.effective.throttle", 0.65f));
    CHECK(fixture.host.emit_float("truck.input.throttle", 0.65f));
    CHECK(fixture.host.emit_s32("truck.engine.gear", 3));
    CHECK(fixture.host.emit_float("truck.effective.clutch", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("required telemetry is missing or stale") != std::string::npos;
        }));
}





TEST_CASE(telemetry_fuel_channel_requests_each_frame_updates)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    const auto fuel_subscription = std::find_if(
        fixture.host.channels.begin(), fixture.host.channels.end(),
        [](const FakeSCSChannelSubscription& channel) {
            return channel.name == "truck.fuel.amount";
        });
    CHECK(fuel_subscription != fixture.host.channels.end());
    if (fuel_subscription != fixture.host.channels.end())
        CHECK((fuel_subscription->flags & SCS_TELEMETRY_CHANNEL_FLAG_each_frame) != 0);

    const auto input_clutch_subscription = std::find_if(
        fixture.host.channels.begin(), fixture.host.channels.end(),
        [](const FakeSCSChannelSubscription& channel) {
            return channel.name == "truck.input.clutch";
        });
    CHECK(input_clutch_subscription != fixture.host.channels.end());
    if (input_clutch_subscription != fixture.host.channels.end())
        CHECK((input_clutch_subscription->flags & SCS_TELEMETRY_CHANNEL_FLAG_each_frame) != 0);
}

TEST_CASE(telemetry_registration_optional_failures_are_reported_but_do_not_abort)
{
    FakeTelemetryRegistrationApi api;
    api.fail_channel_call = 2;
    api.fail_event_call = 1;
    g_fake_telemetry_registration = &api;

    const TelemetryChannelRegistration channels[] =
    {
        { "truck.engine.rpm", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { "truck.fuel.amount", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_none, false },
        { "truck.speed", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true }
    };
    const TelemetryEventRegistration events[] =
    {
        { SCS_TELEMETRY_EVENT_configuration, "configuration", false, fake_telemetry_event_callback },
        { SCS_TELEMETRY_EVENT_frame_end, "frame_end", true, fake_telemetry_frame_end_callback }
    };
    TelemetryRegistrationState state;
    const scs_result_t result = register_telemetry_callbacks(
        fake_register_telemetry_channel, fake_unregister_telemetry_channel,
        fake_register_telemetry_event, fake_unregister_telemetry_event,
        channels, 3, events, 2, fake_telemetry_channel_callback,
        nullptr, state,
        [&api](const char* message) { api.log_messages.emplace_back(message); });

    CHECK_EQ(result, SCS_RESULT_ok);
    CHECK_EQ(state.channels.size(), 2u);
    CHECK_EQ(state.events.size(), 1u);
    CHECK_EQ(api.registered_channels.size(), 2u);
    CHECK_EQ(api.registered_events.size(), 1u);
    CHECK_EQ(api.registered_events[0], SCS_TELEMETRY_EVENT_frame_end);
    CHECK_EQ(api.registered_event_callbacks.size(), 1u);
    CHECK_EQ(api.registered_event_callbacks[0], fake_telemetry_frame_end_callback);
    CHECK_EQ(api.log_messages.size(), 2u);
    CHECK(api.log_messages[0].find(
        "WARNING optional telemetry channel registration failed: truck.fuel.amount") != std::string::npos);
    CHECK(api.log_messages[1].find(
        "WARNING optional telemetry event registration failed: configuration") != std::string::npos);

    state.unregister_all(
        fake_unregister_telemetry_channel,
        fake_unregister_telemetry_event,
        [&api](const char* message) { api.log_messages.emplace_back(message); });
    CHECK(state.empty());
    CHECK_EQ(api.unregistered_events.size(), 1u);
    CHECK_EQ(api.unregistered_events[0], SCS_TELEMETRY_EVENT_frame_end);
    CHECK_EQ(api.unregistered_channels.size(), 2u);
    CHECK_EQ(api.unregistered_channels[0], "truck.speed");
    CHECK_EQ(api.unregistered_channels[1], "truck.engine.rpm");
    g_fake_telemetry_registration = nullptr;
}

TEST_CASE(telemetry_registration_required_channel_failure_rolls_back_prior_channels)
{
    FakeTelemetryRegistrationApi api;
    api.fail_channel_call = 2;
    api.channel_failure = SCS_RESULT_unsupported_type;
    g_fake_telemetry_registration = &api;

    const TelemetryChannelRegistration channels[] =
    {
        { "truck.engine.rpm", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { "truck.input.brake", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { "truck.speed", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true }
    };
    const TelemetryEventRegistration events[] =
    {
        { SCS_TELEMETRY_EVENT_frame_end, "frame_end", true, fake_telemetry_event_callback }
    };
    TelemetryRegistrationState state;
    const scs_result_t result = register_telemetry_callbacks(
        fake_register_telemetry_channel, fake_unregister_telemetry_channel,
        fake_register_telemetry_event, fake_unregister_telemetry_event,
        channels, 3, events, 1, fake_telemetry_channel_callback,
        nullptr, state, quiet_log);

    CHECK_EQ(result, SCS_RESULT_unsupported_type);
    CHECK(state.empty());
    CHECK_EQ(api.registered_channels.size(), 1u);
    CHECK_EQ(api.unregistered_channels.size(), 1u);
    CHECK_EQ(api.unregistered_channels[0], "truck.engine.rpm");
    CHECK(api.registered_events.empty());
    g_fake_telemetry_registration = nullptr;
}

TEST_CASE(telemetry_registration_required_frame_end_failure_rolls_back_channels_and_events)
{
    FakeTelemetryRegistrationApi api;
    api.fail_event_call = 2;
    api.event_failure = SCS_RESULT_not_now;
    g_fake_telemetry_registration = &api;

    const TelemetryChannelRegistration channels[] =
    {
        { "truck.engine.rpm", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true },
        { "truck.speed", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true }
    };
    const TelemetryEventRegistration events[] =
    {
        { SCS_TELEMETRY_EVENT_configuration, "configuration", false, fake_telemetry_event_callback },
        { SCS_TELEMETRY_EVENT_frame_end, "frame_end", true, fake_telemetry_event_callback }
    };
    TelemetryRegistrationState state;
    const scs_result_t result = register_telemetry_callbacks(
        fake_register_telemetry_channel, fake_unregister_telemetry_channel,
        fake_register_telemetry_event, fake_unregister_telemetry_event,
        channels, 2, events, 2, fake_telemetry_channel_callback,
        nullptr, state, quiet_log);

    CHECK_EQ(result, SCS_RESULT_not_now);
    CHECK(state.empty());
    CHECK_EQ(api.registered_channels.size(), 2u);
    CHECK_EQ(api.registered_events.size(), 1u);
    CHECK_EQ(api.unregistered_events.size(), 1u);
    CHECK_EQ(api.unregistered_events[0], SCS_TELEMETRY_EVENT_configuration);
    CHECK_EQ(api.unregistered_channels.size(), 2u);
    CHECK_EQ(api.unregistered_channels[0], "truck.speed");
    CHECK_EQ(api.unregistered_channels[1], "truck.engine.rpm");
    g_fake_telemetry_registration = nullptr;
}

TEST_CASE(telemetry_registration_requires_unregister_functions_for_rollback_safety)
{
    FakeTelemetryRegistrationApi api;
    g_fake_telemetry_registration = &api;
    const TelemetryChannelRegistration channels[] =
    {
        { "truck.engine.rpm", SCS_VALUE_TYPE_float, SCS_TELEMETRY_CHANNEL_FLAG_each_frame, true }
    };
    const TelemetryEventRegistration events[] =
    {
        { SCS_TELEMETRY_EVENT_frame_end, "frame_end", true, fake_telemetry_event_callback }
    };
    TelemetryRegistrationState state;
    const scs_result_t result = register_telemetry_callbacks(
        fake_register_telemetry_channel, nullptr,
        fake_register_telemetry_event, fake_unregister_telemetry_event,
        channels, 1, events, 1, fake_telemetry_channel_callback,
        nullptr, state, quiet_log);

    CHECK_EQ(result, SCS_RESULT_invalid_parameter);
    CHECK(state.empty());
    CHECK_EQ(api.channel_calls, 0);
    CHECK_EQ(api.event_calls, 0);
    g_fake_telemetry_registration = nullptr;
}



TEST_CASE(config_reports_requested_and_effective_values_once_per_load)
{
    g_config_log_messages.clear();
    Config config;
    std::stringstream input(
        "upshift_rpm=4000\n"
        "cruise_economy_min_rpm=800\n"
        "max_forward_gear=40\n"
        "telemetry_logging=true\n"
        "shift_logging=false\n"
        "logging_level=shifts\n");
    CHECK(config.load_from_stream(input, capture_config_log));

    CHECK_NEAR(config.upshift_rpm, 2500.0f, 0.001f);
    CHECK_NEAR(config.cruise_economy_min_rpm, 950.0f, 0.001f);
    CHECK_EQ(config.max_forward_gear, 32);
    CHECK(!config.telemetry_logging);
    CHECK(config.shift_logging);

    const auto count_matching = [](const std::string& needle)
    {
        return std::count_if(
            g_config_log_messages.begin(), g_config_log_messages.end(),
            [&](const std::string& message)
            {
                return message.find(needle) != std::string::npos;
            });
    };
    CHECK_EQ(count_matching("upshift_rpm requested"), 1);
    CHECK_EQ(count_matching("cruise_economy_min_rpm requested"), 1);
    CHECK_EQ(count_matching("max_forward_gear requested"), 1);
    CHECK_EQ(count_matching("telemetry_logging requested 'true', effective false"), 1);
    CHECK_EQ(count_matching("shift_logging requested 'false', effective true"), 1);

    g_config_log_messages.clear();
    std::stringstream in_range(
        "upshift_rpm=1200\n"
        "cruise_economy_min_rpm=1000\n"
        "max_forward_gear=16\n");
    CHECK(config.load_from_stream(in_range, capture_config_log));
    CHECK_EQ(count_matching("requested"), 0);
}

TEST_CASE(config_load_from_stream_rolls_back_after_a_partial_read_failure)
{
    Config config;
    config.upshift_rpm = 1880.0f;
    config.downshift_rpm = 760.0f;
    config.takeoff_gear = 4;
    config.load_adaptive_shifting_enabled = false;
    config.shift_logging = false;

    const std::string first_line = "upshift_rpm=1750\n";
    FailingReadBuffer buffer(
        first_line + "min_upshift_throttle=0.8\n",
        first_line.size() + 5);
    std::istream broken_stream(&buffer);

    CHECK(!config.load_from_stream(broken_stream));
    CHECK(broken_stream.bad());
    CHECK_NEAR(config.upshift_rpm, 1880.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 760.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 4);
    CHECK(!config.load_adaptive_shifting_enabled);
    CHECK(!config.shift_logging);
}

TEST_CASE(config_repeated_stream_loads_reset_omitted_values_to_defaults)
{
    Config config;
    std::stringstream first(
        "upshift_rpm=1750\n"
        "takeoff_gear=4\n"
        "load_adaptive_shifting_enabled=false\n");
    CHECK(config.load_from_stream(first));
    CHECK_NEAR(config.upshift_rpm, 1750.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 4);
    CHECK(!config.load_adaptive_shifting_enabled);

    std::stringstream second("shift_logging=false\n");
    CHECK(config.load_from_stream(second));
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 1);
    CHECK(config.load_adaptive_shifting_enabled);
    CHECK(!config.shift_logging);
}

TEST_CASE(config_load_from_path_creates_missing_file_with_defaults)
{
    const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() /
        ("ecodrive_config_missing_" + std::to_string(unique));
    const std::filesystem::path path = directory / "ecodrive.cfg";
    std::filesystem::create_directories(directory);

    Config config;
    config.upshift_rpm = 1900.0f;
    config.takeoff_gear = 5;
    CHECK(config.load_from_path(path.string()));
    CHECK(std::filesystem::exists(path));
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 1);

    std::ifstream generated(path);
    const std::string contents(
        (std::istreambuf_iterator<char>(generated)),
        std::istreambuf_iterator<char>());
    CHECK(contents.find("takeoff_gear=1") != std::string::npos);
    CHECK(contents.find("cruise_economy_min_rpm=1000") != std::string::npos);
    generated.close();
    std::filesystem::remove_all(directory);
}

TEST_CASE(config_load_from_utf8_path_supports_non_ascii_directory)
{
    const auto unique =
        std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
        std::filesystem::u8path(
            "ecodrive_config_utf8_" + std::to_string(unique) + "_\xE8\xB7\xAF\xE5\xBE\x84");
    const std::filesystem::path path = root / "ecodrive.cfg";
    std::filesystem::create_directories(native_path_from_utf8(root.u8string()));
    {
        std::ofstream output(native_path_from_utf8(path.u8string()));
        CHECK(output.is_open());
        output << "upshift_rpm=1650\n";
    }

    Config config;
    CHECK(config.load_from_path(path.u8string()));
    CHECK_NEAR(config.upshift_rpm, 1650.0f, 0.001f);

    std::filesystem::remove_all(native_path_from_utf8(root.u8string()));
}

TEST_CASE(config_failed_path_load_preserves_existing_runtime_settings)
{
    const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
        ("ecodrive_config_unwritable_" + std::to_string(unique));
    const std::filesystem::path path = root / "missing-parent" / "ecodrive.cfg";
    std::filesystem::remove_all(root);

    Config config;
    config.upshift_rpm = 1880.0f;
    config.downshift_rpm = 760.0f;
    config.takeoff_gear = 4;
    config.shift_logging = false;

    CHECK(!config.load_from_path(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1880.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 760.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 4);
    CHECK(!config.shift_logging);
}

TEST_CASE(config_path_reload_applies_new_values_and_resets_omitted_settings)
{
    const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() /
        ("ecodrive_config_reload_" + std::to_string(unique));
    const std::filesystem::path path = directory / "ecodrive.cfg";
    std::filesystem::create_directories(directory);

    {
        std::ofstream first(path);
        first << "upshift_rpm=1750\n"
              << "takeoff_gear=4\n"
              << "load_adaptive_shifting_enabled=false\n";
    }

    Config config;
    CHECK(config.load_from_path(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1750.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 4);
    CHECK(!config.load_adaptive_shifting_enabled);

    {
        std::ofstream second(path, std::ios::trunc);
        second << "shift_logging=false\n";
    }

    CHECK(config.load_from_path(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 1);
    CHECK(config.load_adaptive_shifting_enabled);
    CHECK(!config.shift_logging);
    std::filesystem::remove_all(directory);
}

TEST_CASE(config_reload_recovers_after_initial_load_failure)
{
    const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
        ("ecodrive_config_initial_failure_" + std::to_string(unique));
    const std::filesystem::path path = root / "missing-parent" / "ecodrive.cfg";
    std::filesystem::remove_all(root);

    Config config;
    config.upshift_rpm = 1880.0f;
    CHECK(!config.load_from_path(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1880.0f, 0.001f);

    std::filesystem::create_directories(path.parent_path());
    {
        std::ofstream output(path);
        output << "upshift_rpm=1770\n";
    }

    // The failed first load left no file timestamp baseline. The new file
    // must still pass through the same stability gate and load on poll two.
    CHECK(!config.check_and_reload_if_modified(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1880.0f, 0.001f);
    CHECK(config.check_and_reload_if_modified(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1770.0f, 0.001f);
    std::filesystem::remove_all(root);
}


TEST_CASE(config_reload_waits_for_file_size_and_timestamp_to_stabilize)
{
    const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() /
        ("ecodrive_config_partial_write_" + std::to_string(unique));
    const std::filesystem::path path = directory / "ecodrive.cfg";
    std::filesystem::create_directories(directory);

    {
        std::ofstream initial(path);
        initial << "upshift_rpm=1200\n";
    }

    Config config;
    CHECK(config.load_from_path(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);

    // The first save only contains the first line. A reload poll must record
    // the new file version without applying this incomplete intermediate.
    {
        std::ofstream partial(path, std::ios::trunc);
        partial << "upshift_rpm=1750\n";
    }
    CHECK(!config.check_and_reload_if_modified(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);

    // The editor completes the file in another write. The new size/timestamp
    // restarts the stability window, so the partial version is never applied.
    {
        std::ofstream remainder(path, std::ios::app);
        remainder << "downshift_rpm=800\n";
    }
    CHECK(!config.check_and_reload_if_modified(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);
    CHECK(config.check_and_reload_if_modified(path.string()));
    CHECK_NEAR(config.upshift_rpm, 1750.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 800.0f, 0.001f);

    std::filesystem::remove_all(directory);
}

TEST_CASE(config_defaults_match_the_documented_baseline)
{
    Config config;
    CHECK(!config.high_throttle_upshift_enabled);
    CHECK_NEAR(config.high_throttle_upshift_throttle, 0.70f, 0.001f);
    CHECK_NEAR(config.high_throttle_upshift_rpm, 1550.0f, 0.001f);
    CHECK_NEAR(config.skip_upshift_rpm, 0.0f, 0.001f);
    CHECK_NEAR(config.skip_upshift_max_cargo_kg, 50000.0f, 0.001f);
    CHECK_NEAR(config.upshift_rpm, 1200.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 900.0f, 0.001f);
    CHECK_NEAR(config.min_upshift_throttle, 0.10f, 0.001f);
    CHECK_EQ(config.automatic_shift_cooldown_ms, 250u);
    CHECK_EQ(config.max_forward_gear, 16);
    CHECK_EQ(config.takeoff_gear, 1);
    CHECK(config.multi_upshift_enabled);
    CHECK_EQ(config.multi_upshift_max_gear, 16);
    CHECK(config.in_gear_coasting_enabled);
    CHECK(config.cruise_sailing_enabled);
    CHECK_EQ(config.coast_downshift_gears, 2u);
    CHECK_EQ(config.coast_zero_throttle_delay_updates, 60u);
    CHECK_NEAR(config.cruise_sailing_max_overspeed_mps, 0.0f, 0.001f);
    CHECK_NEAR(config.cruise_sailing_speed_limit_margin_mps, 0.0f, 0.001f);
    CHECK(!config.cruise_sailing_exit_on_brake);
    CHECK(!config.cruise_sailing_exit_on_retarder);
    CHECK_EQ(config.cruise_sailing_exit_debounce_updates, 18u);
    CHECK_EQ(config.gearbox_mode_resync_request, 0u);
    CHECK_EQ(config.truck_knowledge_report_request, 0u);
    CHECK_EQ(config.truck_knowledge_export_request, 0u);
    CHECK_EQ(config.truck_knowledge_reset_request, 0u);
    CHECK_EQ(config.restore_wait_updates, 2u);
    CHECK(config.cruise_economy_enabled);
    CHECK_NEAR(config.cruise_economy_min_rpm, 1000.0f, 0.001f);
    CHECK(config.adaptive_learning_enabled);
    CHECK(config.brake_downshift_enabled);
    CHECK(config.brake_automatic_handoff_enabled);
    CHECK_NEAR(config.brake_automatic_handoff_threshold, 0.65f, 0.001f);
    CHECK(config.grade_detection_enabled);
    CHECK(config.retarder_downshift_enabled);
    CHECK(config.speed_limit_awareness_enabled);
    CHECK(!config.telemetry_logging);
    CHECK(config.shift_logging);
    CHECK_EQ(config.trip_summary_interval_minutes, 5u);
}

TEST_CASE(config_active_truck_profile_action_counters_default_parse_and_reject_overflow)
{
    Config defaults;
    CHECK_EQ(defaults.truck_knowledge_export_request, 0u);
    CHECK_EQ(defaults.truck_knowledge_reset_request, 0u);

    Config parsed;
    std::istringstream valid(
        "truck_knowledge_export_request=17\n"
        "truck_knowledge_reset_request=29\n");
    CHECK(parsed.load_from_stream(valid));
    CHECK_EQ(parsed.truck_knowledge_export_request, 17u);
    CHECK_EQ(parsed.truck_knowledge_reset_request, 29u);

    Config overflow;
    std::istringstream invalid(
        "truck_knowledge_export_request=4294967296\n"
        "truck_knowledge_reset_request=4294967296\n");
    CHECK(!overflow.load_from_stream(invalid));
    CHECK_EQ(overflow.truck_knowledge_export_request, 0u);
    CHECK_EQ(overflow.truck_knowledge_reset_request, 0u);

    Config negative;
    std::istringstream negative_input(
        "truck_knowledge_export_request=-1\n"
        "truck_knowledge_reset_request=-1\n");
    CHECK(!negative.load_from_stream(negative_input));
    CHECK_EQ(negative.truck_knowledge_export_request, 0u);
    CHECK_EQ(negative.truck_knowledge_reset_request, 0u);
}

TEST_CASE(config_parser_reads_values_and_ignores_comments_and_unknown_keys)
{
    Config config;
    std::istringstream input(
        "# leading comment\n"
        "; semicolon comment\n"
        "[legacy section]\n"
        "  upshift_rpm = 1450 \n"
        "downshift_rpm=1000\n"
        "multi_upshift_enabled=OFF\n"
        "multi_upshift_max_gear=12\n"
        "neutral_coasting_enabled=0\n"
        "cruise_sailing_enabled=off\n"
        "cruise_sailing_max_overspeed_mps=6.5\n"
        "cruise_sailing_speed_limit_margin_mps=4.5\n"
        "cruise_sailing_exit_on_brake=yes\n"
        "cruise_sailing_exit_on_retarder=on\n"
        "cruise_sailing_exit_debounce_updates=24\n"
        "gearbox_mode_resync_request=19\n"
        "retarder_downshift_enabled=yes\n"
        "speed_limit_awareness_enabled=no\n"
        "trip_summary_interval_minutes=0\n"
        "unknown_future_setting=123\n");

    CHECK(config.load_from_stream(input));
    CHECK_NEAR(config.upshift_rpm, 1450.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 1000.0f, 0.001f);
    CHECK(!config.multi_upshift_enabled);
    CHECK_EQ(config.multi_upshift_max_gear, 12);
    CHECK(!config.in_gear_coasting_enabled);
    CHECK(!config.cruise_sailing_enabled);
    CHECK_NEAR(config.cruise_sailing_max_overspeed_mps, 6.5f, 0.001f);
    CHECK_NEAR(config.cruise_sailing_speed_limit_margin_mps, 4.5f, 0.001f);
    CHECK(config.cruise_sailing_exit_on_brake);
    CHECK(config.cruise_sailing_exit_on_retarder);
    CHECK_EQ(config.cruise_sailing_exit_debounce_updates, 24u);
    CHECK_EQ(config.gearbox_mode_resync_request, 19u);
    CHECK(config.retarder_downshift_enabled);
    CHECK(!config.speed_limit_awareness_enabled);
    CHECK_EQ(config.trip_summary_interval_minutes, 0u);
}

TEST_CASE(config_parser_rejects_malformed_and_non_finite_values)
{
    Config config;
    config.upshift_rpm = 1750.0f;
    config.downshift_rpm = 760.0f;
    config.takeoff_gear = 4;
    config.high_throttle_upshift_enabled = true;
    config.restore_wait_updates = 9;
    std::istringstream input(
        "upshift_rpm=nan\n"
        "downshift_rpm=900rpm\n"
        "min_upshift_throttle=inf\n"
        "high_throttle_upshift_enabled=perhaps\n"
        "high_throttle_upshift_throttle=nan\n"
        "high_throttle_upshift_rpm=1550rpm\n"
        "skip_upshift_rpm=inf\n"
        "skip_upshift_max_cargo_kg=heavy\n"
        "automatic_shift_cooldown_ms=250ms\n"
        "multi_upshift_enabled=maybe\n"
        "restore_wait_updates=3xyz\n");

    CHECK(!config.load_from_stream(input));
    CHECK_NEAR(config.upshift_rpm, 1750.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 760.0f, 0.001f);
    CHECK_EQ(config.takeoff_gear, 4);
    CHECK(config.high_throttle_upshift_enabled);
    CHECK_EQ(config.restore_wait_updates, 9u);
    CHECK_NEAR(config.high_throttle_upshift_rpm, 1550.0f, 0.001f);
    CHECK_NEAR(config.skip_upshift_rpm, 0.0f, 0.001f);
    CHECK_NEAR(config.skip_upshift_max_cargo_kg, 50000.0f, 0.001f);
    CHECK_EQ(config.automatic_shift_cooldown_ms, 250u);
    CHECK(config.multi_upshift_enabled);
}

TEST_CASE(config_parser_rejects_negative_unsigned_values)
{
    Config config;
    std::istringstream input(
        "automatic_shift_cooldown_ms=-1\n"
        "coast_zero_throttle_delay_updates=-2\n"
        "restore_wait_updates=-3\n"
        "gearbox_mode_resync_request=-5\n"
        "trip_summary_interval_minutes=-4\n");

    CHECK(!config.load_from_stream(input));
    CHECK_EQ(config.automatic_shift_cooldown_ms, 250u);
    CHECK_EQ(config.coast_zero_throttle_delay_updates, 60u);
    CHECK_EQ(config.restore_wait_updates, 2u);
    CHECK_EQ(config.gearbox_mode_resync_request, 0u);
    CHECK_EQ(config.trip_summary_interval_minutes, 5u);
}

TEST_CASE(config_parser_clamps_numeric_values_to_supported_ranges)
{
    Config config;
    std::istringstream input(
        "upshift_rpm=10000\n"
        "downshift_rpm=3000\n"
        "min_upshift_throttle=2\n"
        "high_throttle_upshift_enabled=true\n"
        "high_throttle_upshift_throttle=5\n"
        "high_throttle_upshift_rpm=3000\n"
        "skip_upshift_rpm=3000\n"
        "skip_upshift_max_cargo_kg=200000\n"
        "restore_throttle=-1\n"
        "max_forward_gear=99\n"
        "takeoff_gear=0\n"
        "multi_upshift_max_gear=99\n"
        "coast_downshift_gears=99\n"
        "restore_wait_updates=0\n"
        "coast_zero_throttle_delay_updates=5000\n"
        "automatic_shift_cooldown_ms=1\n"
        "hillclimb_throttle_threshold=0\n"
        "hillclimb_rpm_threshold=5000\n"
        "load_downshift_rpm=100\n"
        "cruise_economy_min_rpm=3000\n"
        "brake_downshift_threshold=0\n"
        "brake_automatic_handoff_enabled=false\n"
        "brake_automatic_handoff_threshold=0\n"
        "trip_summary_interval_minutes=999\n");

    CHECK(config.load_from_stream(input));
    CHECK_NEAR(config.upshift_rpm, 2500.0f, 0.001f);
    CHECK_NEAR(config.downshift_rpm, 2000.0f, 0.001f);
    CHECK_NEAR(config.min_upshift_throttle, 1.0f, 0.001f);
    CHECK(config.high_throttle_upshift_enabled);
    CHECK_NEAR(config.high_throttle_upshift_throttle, 1.0f, 0.001f);
    CHECK_NEAR(config.high_throttle_upshift_rpm, 2000.0f, 0.001f);
    CHECK_NEAR(config.skip_upshift_rpm, 2200.0f, 0.001f);
    CHECK_NEAR(config.skip_upshift_max_cargo_kg, 100000.0f, 0.001f);
    CHECK_NEAR(config.restore_throttle, 0.01f, 0.001f);
    CHECK_EQ(config.max_forward_gear, 32);
    CHECK_EQ(config.takeoff_gear, 1);
    CHECK_EQ(config.multi_upshift_max_gear, 32);
    CHECK_EQ(config.coast_downshift_gears, 3u);
    CHECK_EQ(config.restore_wait_updates, 1u);
    CHECK_EQ(config.coast_zero_throttle_delay_updates, 300u);
    CHECK_EQ(config.automatic_shift_cooldown_ms, 50u);
    CHECK_NEAR(config.hillclimb_throttle_threshold, 0.10f, 0.001f);
    CHECK_NEAR(config.hillclimb_rpm_threshold, 2200.0f, 0.001f);
    CHECK_NEAR(config.load_downshift_rpm, 500.0f, 0.001f);
    CHECK_NEAR(config.cruise_economy_min_rpm, 1200.0f, 0.001f);
    CHECK_NEAR(config.brake_downshift_threshold, 0.05f, 0.001f);
    CHECK(!config.brake_automatic_handoff_enabled);
    CHECK_NEAR(config.brake_automatic_handoff_threshold, 0.30f, 0.001f);
    CHECK_EQ(config.trip_summary_interval_minutes, 120u);
}

TEST_CASE(config_trace_capture_is_opt_in_and_file_size_is_bounded)
{
    Config config;
    CHECK(!config.telemetry_trace_enabled);
    CHECK_EQ(config.telemetry_trace_max_file_mb, 16u);

    std::istringstream enabled(
        "telemetry_trace_enabled=true\n"
        "telemetry_trace_max_file_mb=24\n");
    CHECK(config.load_from_stream(enabled));
    CHECK(config.telemetry_trace_enabled);
    CHECK_EQ(config.telemetry_trace_max_file_mb, 24u);

    std::istringstream bounded(
        "telemetry_trace_enabled=off\n"
        "telemetry_trace_max_file_mb=999\n");
    CHECK(config.load_from_stream(bounded));
    CHECK(!config.telemetry_trace_enabled);
    CHECK_EQ(config.telemetry_trace_max_file_mb, 64u);
}

TEST_CASE(config_logging_level_overrides_legacy_boolean_keys)
{
    Config config;
    std::istringstream input(
        "telemetry_logging=off\n"
        "shift_logging=off\n"
        "logging_level=verbose\n"
        "telemetry_logging=off\n"
        "shift_logging=off\n");

    CHECK(config.load_from_stream(input));
    CHECK(config.telemetry_logging);
    CHECK(config.shift_logging);
}

TEST_CASE(config_legacy_logging_booleans_work_without_logging_level)
{
    Config config;
    std::istringstream input(
        "telemetry_logging=YES\n"
        "shift_logging=off\n");

    CHECK(config.load_from_stream(input));
    CHECK(config.telemetry_logging);
    CHECK(!config.shift_logging);
}

// -----------------------------------------------------------------------------
// Powertrain calculations and wheel-radius calibration.
// -----------------------------------------------------------------------------

TEST_CASE(powertrain_engine_rpm_uses_wheel_gear_and_differential_ratios)
{
    const PowertrainContext context = standard_powertrain();
    constexpr float speed = 10.0f;
    constexpr float wheel_rpm = (speed / 0.5f) * (60.0f / 6.2831853f);
    const float expected = wheel_rpm * 3.0f * 3.5f;

    CHECK(context.has_usable_ratio_data());
    CHECK_NEAR(context.calculate_engine_rpm(2, speed), expected, 0.1f);
}

TEST_CASE(powertrain_engine_rpm_is_symmetric_for_reverse_speed)
{
    const PowertrainContext context = standard_powertrain();
    CHECK_NEAR(
        context.calculate_engine_rpm(3, -12.0f),
        context.calculate_engine_rpm(3, 12.0f),
        0.001f);
}

TEST_CASE(powertrain_engine_rpm_returns_zero_for_invalid_inputs)
{
    PowertrainContext context = standard_powertrain();
    CHECK_NEAR(context.calculate_engine_rpm(0, 20.0f), 0.0f, 0.001f);
    CHECK_NEAR(context.calculate_engine_rpm(99, 20.0f), 0.0f, 0.001f);
    CHECK_NEAR(context.calculate_engine_rpm(1, 0.05f), 0.0f, 0.001f);

    context.wheel_radius = std::numeric_limits<float>::quiet_NaN();
    CHECK_NEAR(context.calculate_engine_rpm(1, 20.0f), 0.0f, 0.001f);

    context = standard_powertrain();
    CHECK_NEAR(
        context.calculate_engine_rpm(
            1, std::numeric_limits<float>::infinity()),
        0.0f,
        0.001f);
}

TEST_CASE(powertrain_wheel_radius_calibration_recovers_the_known_radius)
{
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[1] = 2.0f;
    constexpr float known_radius = 0.50f;
    constexpr float speed =
        known_radius * 6.2831853f * 1200.0f / (60.0f * 2.0f * 3.5f);

    context.wheel_radius = 0.51f;
    context.calibrate_wheel_radius(2, speed, 1200.0f);

    CHECK(context.wheel_radius_calibrated);
    CHECK_NEAR(context.wheel_radius, known_radius, 0.001f);
}

TEST_CASE(powertrain_wheel_radius_calibration_smooths_later_samples)
{
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[1] = 2.0f;
    context.wheel_radius = 0.50f;
    context.wheel_radius_calibrated = true;

    constexpr float next_radius = 0.55f;
    constexpr float speed =
        next_radius * 6.2831853f * 1200.0f / (60.0f * 2.0f * 3.5f);

    context.calibrate_wheel_radius(2, speed, 1200.0f);
    CHECK_NEAR(context.wheel_radius, 0.501f, 0.0001f);
}

TEST_CASE(powertrain_wheel_radius_calibration_rejects_implausible_samples)
{
    PowertrainContext context = standard_powertrain();
    context.wheel_radius = 0.51f;

    context.calibrate_wheel_radius(2, 1.0f, 1200.0f);
    context.calibrate_wheel_radius(2, 20.0f, 500.0f);
    context.calibrate_wheel_radius(
        2, std::numeric_limits<float>::quiet_NaN(), 1200.0f);
    context.calibrate_wheel_radius(2, 20.0f, 1200.0f, 0.20f);
    context.calibrate_wheel_radius(2, 20.0f, 1200.0f, 1.00f);
    context.calibrate_wheel_radius(2, 20.0f, 1200.0f, 0.0f, true);
    context.calibrate_wheel_radius(2, 20.0f, 1200.0f, 0.0f, false, false);

    CHECK(!context.wheel_radius_calibrated);
    CHECK_NEAR(context.wheel_radius, 0.51f, 0.0001f);
}

// -----------------------------------------------------------------------------
// Adaptive learning observations and cruise RPM floor.
// -----------------------------------------------------------------------------


TEST_CASE(adaptive_learning_storage_uses_stable_fnv1a64_filename)
{
    CHECK_EQ(
        learning_file_name_for_id("hello"),
        std::string("ecodrive-learning-a430d84680aabd0b.dat"));
    CHECK(learning_file_name_for_id("").empty());
    CHECK(legacy_learning_file_name_for_id("hello") !=
          learning_file_name_for_id("hello"));
}

TEST_CASE(adaptive_learning_storage_resolves_directory_from_module_path)
{
    CHECK_EQ(
        learning_directory_from_module_path(
            "C:\\Games\\ETS2\\bin\\win_x64\\plugins\\ecodrive.dll"),
        std::string("C:\\Games\\ETS2\\bin\\win_x64\\plugins\\"));
    CHECK_EQ(
        learning_directory_from_module_path("/opt/ets2/plugins/ecodrive.dll"),
        std::string("/opt/ets2/plugins/"));
    CHECK(learning_directory_from_module_path("ecodrive.dll").empty());
    CHECK_EQ(
        truck_knowledge_path_from_module_path(
            R"(C:\Games\ETS2\plugins\ecodrive.dll)"),
        std::string(R"(C:\Games\ETS2\plugins\ecodrive-trucks.dat)"));
    CHECK(truck_knowledge_path_from_module_path("ecodrive.dll").empty());
}


TEST_CASE(learning_storage_uses_one_stable_fnv1a_hash_for_canonical_plugin_paths)
{
    const std::string truck_id = "eurotrucks2";
    const std::string expected_filename =
        "ecodrive-learning-6e26cd4b9c5c946e.dat";

    CHECK_EQ(
        learning_file_name_for_id(truck_id),
        expected_filename);
    CHECK_EQ(
        learning_path_from_module_path(
            truck_id, R"(C:\Games\ETS2\plugins\ecodrive.dll)"),
        std::string(R"(C:\Games\ETS2\plugins\)") + expected_filename);

    // Renaming the module must not change the path when it stays in the same
    // plugin directory.
    CHECK_EQ(
        learning_path_from_module_path(
            truck_id, R"(C:\Games\ETS2\plugins\renamed-plugin.dll)"),
        learning_path_from_module_path(
            truck_id, R"(C:\Games\ETS2\plugins\ecodrive.dll)"));

    CHECK_EQ(
        learning_path_from_module_path(
            truck_id, "D:/Games/ATS/plugins/ecodrive.dll"),
        std::string("D:/Games/ATS/plugins/") + expected_filename);
}

TEST_CASE(learning_storage_keeps_old_hash_and_executable_paths_read_only_for_migration)
{
    const std::string truck_id = "eurotrucks2";
    const std::string legacy_filename =
        "ecodrive-learning-4d0384a6793c3ecc.dat";
    const std::string current_filename =
        "ecodrive-learning-6e26cd4b9c5c946e.dat";

    const auto paths = legacy_learning_paths_from_module_paths(
        truck_id,
        R"(C:\Games\ETS2\plugins\ecodrive.dll)",
        R"(C:\Games\ETS2\bin\win_x64\eurotrucks2.exe)");

    CHECK_EQ(paths.size(), 2u);
    CHECK_EQ(
        paths[0],
        std::string(R"(C:\Games\ETS2\plugins\)") + legacy_filename);
    CHECK_EQ(
        paths[1],
        std::string(R"(C:\Games\ETS2\bin\win_x64\)") + current_filename);

    // The executable path is a legacy read location only. It must not be used
    // as the canonical destination when module discovery fails.
    CHECK(learning_path_from_module_path(truck_id, "").empty());
}

TEST_CASE(telemetry_imports_legacy_learning_filename_and_saves_to_canonical_path)
{
    const std::string truck_id = "ecodrive-legacy-import-integration-test";
    const std::string module_path = current_module_path_utf8();
    const std::string executable_path = executable_module_path_utf8();
    const PersistenceStore paths(module_path, executable_path);
    const std::vector<std::string> legacy_paths =
        paths.legacy_learning_paths_for_id(truck_id);
    const std::string canonical_path = paths.learning_path_for_id(truck_id);

    CHECK(!module_path.empty());
    CHECK(!executable_path.empty());
    CHECK(!legacy_paths.empty());
    CHECK(!canonical_path.empty());
    if (legacy_paths.empty() || canonical_path.empty())
        return;

    const std::filesystem::path legacy_file =
        native_path_from_utf8(legacy_paths.front());
    const std::filesystem::path canonical_file =
        native_path_from_utf8(canonical_path);
    std::error_code cleanup_error;
    std::filesystem::remove(legacy_file, cleanup_error);
    cleanup_error.clear();
    std::filesystem::remove(canonical_file, cleanup_error);

    AdaptiveLearner legacy_learner;
    legacy_learner.start_observation(2, 3, 20.0f, 0.2f, 0.0f);
    legacy_learner.finish_observation(
        19.9f, 1400.0f, false, false, quiet_log);
    CHECK(legacy_learner.has_data());

    std::stringstream serialized_legacy;
    CHECK(legacy_learner.save_to_stream(serialized_legacy));
    {
        std::ofstream output(
            legacy_file, std::ios::out | std::ios::trunc | std::ios::binary);
        CHECK(output.is_open());
        output << serialized_legacy.str();
        output.close();
        CHECK(output.good());
    }

    InputDevice input;
    Telemetry telemetry(
        input, std::string{}, std::make_shared<ManualTimeSource>());
    TelemetryTestAccess::load_learning_for_truck(telemetry, truck_id);

    CHECK_EQ(
        TelemetryTestAccess::local_shift_observations(telemetry),
        legacy_learner.total_observations());
    CHECK_EQ(
        TelemetryTestAccess::learning_file_path(telemetry), canonical_path);
    CHECK(!std::filesystem::exists(canonical_file));

    // The loader imports from the old read-only location; the next normal
    // profile save writes the restored data to the canonical module path.
    TelemetryTestAccess::save_learning_for_current_truck(telemetry);
    CHECK(std::filesystem::exists(canonical_file));
    std::string canonical_snapshot;
    CHECK(paths.read_file(canonical_path, canonical_snapshot));
    std::istringstream restored_input(canonical_snapshot);
    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(restored_input));
    CHECK_EQ(restored.total_observations(), legacy_learner.total_observations());

    cleanup_error.clear();
    std::filesystem::remove(legacy_file, cleanup_error);
    cleanup_error.clear();
    std::filesystem::remove(canonical_file, cleanup_error);
}

TEST_CASE(learning_storage_rejects_empty_ids_and_paths)
{
    CHECK(learning_file_name_for_id("").empty());
    CHECK(legacy_learning_file_name_for_id("").empty());
    CHECK(learning_path_from_module_path("", R"(C:\plugins\ecodrive.dll)").empty());
    CHECK(learning_path_from_module_path("truck", "ecodrive.dll").empty());
    CHECK(legacy_learning_paths_from_module_paths(
        "", R"(C:\plugins\ecodrive.dll)", R"(C:\game\ets2.exe)").empty());
}


TEST_CASE(learning_profile_key_separates_truck_and_transmission_configuration)
{
    const std::vector<float> ratios{4.0f, 3.0f, 2.0f, 1.5f};
    const std::string original =
        learning_profile_key("truck-A", 4, 3.2f, ratios);
    const std::string other_truck =
        learning_profile_key("truck-B", 4, 3.2f, ratios);
    const std::string other_transmission =
        learning_profile_key("truck-A", 4, 3.2f, {4.0f, 2.8f, 1.9f, 1.4f});

    CHECK(!original.empty());
    CHECK(original != other_truck);
    CHECK(original != other_transmission);
    CHECK(learning_profile_key("", 4, 3.2f, ratios).empty());
}

TEST_CASE(file_path_utils_resolves_the_module_containing_code_and_executable)
{
    const std::string module_path = current_module_path_utf8();
    const std::string executable_path = executable_module_path_utf8();

    CHECK(!module_path.empty());
    CHECK(!executable_path.empty());

    const std::filesystem::path native_module =
        native_path_from_utf8(module_path);
    const std::filesystem::path native_executable =
        native_path_from_utf8(executable_path);
    CHECK(std::filesystem::exists(native_module));
    CHECK(std::filesystem::exists(native_executable));
    CHECK(std::filesystem::equivalent(native_module, native_executable));
}

TEST_CASE(persistence_store_resolves_module_relative_paths_and_keeps_file_identities_separate)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_persistence_paths";
    const std::filesystem::path plugins = root / "plugins";
    const std::filesystem::path executable = root / "game" / "ets2.exe";
    std::filesystem::create_directories(plugins);
    std::filesystem::create_directories(executable.parent_path());

    const std::string module_path = (plugins / "ecodrive.dll").u8string();
    const std::string executable_path = executable.u8string();
    const PersistenceStore store(module_path, executable_path);

    CHECK_EQ(
        store.log_file_path(),
        (plugins / "ecodrive.log").u8string());
    CHECK_EQ(
        store.truck_knowledge_path(),
        (plugins / "ecodrive-trucks.dat").u8string());

    const std::string profile_path =
        store.learning_path_for_id("truck-A|gearbox=12-speed");
    CHECK(!profile_path.empty());
    CHECK(profile_path != store.truck_knowledge_path());
    CHECK(profile_path.find("ecodrive-learning-") != std::string::npos);

    const PersistenceStore renamed_module(
        (plugins / "my-renamed-plugin.dll").u8string(), executable_path);
    CHECK_EQ(
        renamed_module.learning_path_for_id("truck-A|gearbox=12-speed"),
        profile_path);
    CHECK_EQ(renamed_module.log_file_path(), store.log_file_path());

    const auto legacy = store.legacy_learning_paths_for_id("truck-A");
    CHECK_EQ(legacy.size(), 2u);
    CHECK_EQ(
        legacy[0],
        (plugins / legacy_learning_file_name_for_id("truck-A")).u8string());
    CHECK_EQ(
        legacy[1],
        (executable.parent_path() /
         learning_file_name_for_id("truck-A")).u8string());

    std::filesystem::remove_all(root);
}

TEST_CASE(persistence_store_reads_and_atomically_writes_paths_longer_than_max_path)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_persistence_long_path";
    std::filesystem::path long_directory = root;
    for (int i = 0; i < 8; ++i)
        long_directory /= "nested_path_component_" + std::string(30, 'x');

    const std::string long_directory_utf8 = long_directory.u8string();
    std::filesystem::create_directories(
        native_path_from_utf8(long_directory_utf8));

    const PersistenceStore store(
        (long_directory / "renamed-eco-plugin.dll").u8string(),
        (root / "ets2.exe").u8string());
    const std::string path = store.learning_path_for_id("long-path-truck-profile");

    CHECK(path.size() > 260u);
    CHECK(store.write_atomically(path, "long-path-snapshot"));
    std::string loaded;
    CHECK(store.read_file(path, loaded));
    CHECK_EQ(loaded, std::string("long-path-snapshot"));

    // std::filesystem::remove_all does not reliably traverse the
    // extended-length path on the Windows runner. Remove the leaf file and
    // walk the created directories with the same wide-path API as the store.
    const std::filesystem::path native_profile =
        native_path_from_utf8(path);
    CHECK(DeleteFileW(native_profile.c_str()) != 0);

    std::filesystem::path directory_to_remove = long_directory;
    while (directory_to_remove != root)
    {
        const std::filesystem::path native_directory =
            native_path_from_utf8(directory_to_remove.u8string());
        CHECK(RemoveDirectoryW(native_directory.c_str()) != 0);
        directory_to_remove = directory_to_remove.parent_path();
    }
    const std::filesystem::path native_root =
        native_path_from_utf8(root.u8string());
    CHECK(RemoveDirectoryW(native_root.c_str()) != 0);
}

TEST_CASE(persistence_store_atomic_failure_preserves_previous_file_and_retries_snapshot)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_persistence_atomic_failure";
    std::filesystem::create_directories(root);

    PersistenceStore store(
        (root / "renamed-plugin.dll").u8string(),
        (root / "ets2.exe").u8string());
    const std::string target_utf8 =
        store.learning_path_for_id("atomic-failure-test-profile");
    const std::filesystem::path target =
        native_path_from_utf8(target_utf8);
    {
        std::ofstream original(target, std::ios::binary);
        original << "previous-valid-snapshot";
    }

    // Deny FILE_SHARE_DELETE so the final atomic replacement fails on Windows.
    // The failed save must leave the complete prior file untouched.
    const std::filesystem::path native_target =
        native_path_from_utf8(target_utf8);
    HANDLE lock = CreateFileW(
        native_target.c_str(), GENERIC_READ, FILE_SHARE_READ,
        nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    CHECK(lock != INVALID_HANDLE_VALUE);

    CHECK(!store.write_atomically(target_utf8, "replacement-snapshot"));
    {
        std::ifstream input(target, std::ios::binary);
        const std::string unchanged(
            (std::istreambuf_iterator<char>(input)),
            std::istreambuf_iterator<char>());
        CHECK_EQ(unchanged, std::string("previous-valid-snapshot"));
    }

    CHECK(!store.save_snapshot(target_utf8, "deferred-latest-snapshot"));
    CHECK_EQ(store.pending_snapshot_count(), 1u);
    std::string queued_snapshot;
    CHECK(store.read_pending_snapshot(target_utf8, queued_snapshot));
    CHECK_EQ(queued_snapshot, std::string("deferred-latest-snapshot"));
    CHECK_EQ(store.retry_pending_snapshots(), 0u);
    CHECK_EQ(store.pending_snapshot_count(), 1u);

    if (lock != INVALID_HANDLE_VALUE)
        CloseHandle(lock);

    CHECK_EQ(store.retry_pending_snapshots(), 1u);
    CHECK_EQ(store.pending_snapshot_count(), 0u);
    std::string recovered;
    CHECK(store.read_file(target_utf8, recovered));
    CHECK_EQ(recovered, std::string("deferred-latest-snapshot"));

    // A later successful save uses the same path and clears stale deferred data.
    CHECK(store.save_snapshot(target_utf8, "newest-snapshot"));
    CHECK_EQ(store.pending_snapshot_count(), 0u);
    CHECK(store.read_file(target_utf8, recovered));
    CHECK_EQ(recovered, std::string("newest-snapshot"));

    std::filesystem::remove_all(root);
}

TEST_CASE(persistence_store_recovers_deferred_snapshot_after_store_reconstruction)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
            "ecodrive_persistence_durable_retry_journal";
    const std::filesystem::path plugin_directory = root / "plugins";
    std::filesystem::create_directories(plugin_directory);

    const std::string module_path =
        (plugin_directory / "renamed-eco-plugin.dll").u8string();
    const std::string executable_path = (root / "ets2.exe").u8string();
    const std::string target_path =
        PersistenceStore(module_path, executable_path)
            .learning_path_for_id("durable-journal-recovery");
    const std::filesystem::path native_target =
        native_path_from_utf8(target_path);
    {
        std::ofstream initial(
            native_target, std::ios::out | std::ios::trunc | std::ios::binary);
        initial << "previous-valid-snapshot";
    }

    const PersistenceStore path_helper(module_path, executable_path);
    const std::string journal_path = path_helper.pending_journal_path();
    CHECK(!journal_path.empty());
    CHECK(!std::filesystem::exists(native_path_from_utf8(journal_path)));

    HANDLE lock = CreateFileW(
        native_target.c_str(), GENERIC_READ, FILE_SHARE_READ,
        nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    CHECK(lock != INVALID_HANDLE_VALUE);
    {
        PersistenceStore failing_store(module_path, executable_path);
        CHECK(!failing_store.save_snapshot(
            target_path, "durable-deferred-snapshot"));
        CHECK_EQ(failing_store.pending_snapshot_count(), 1u);
        CHECK(std::filesystem::exists(native_path_from_utf8(journal_path)));
    }
    if (lock != INVALID_HANDLE_VALUE)
        CloseHandle(lock);

    // Reconstructing the store simulates a process restart: the retry queue is
    // gone from memory and must be restored solely from the atomic journal.
    PersistenceStore recovered_store(module_path, executable_path);
    CHECK_EQ(recovered_store.pending_snapshot_count(), 1u);
    std::string queued;
    CHECK(recovered_store.read_pending_snapshot(target_path, queued));
    CHECK_EQ(queued, std::string("durable-deferred-snapshot"));

    CHECK_EQ(recovered_store.retry_pending_snapshots(), 1u);
    CHECK_EQ(recovered_store.pending_snapshot_count(), 0u);
    CHECK(!std::filesystem::exists(native_path_from_utf8(journal_path)));
    PersistenceStore reader(module_path, executable_path);
    std::string saved;
    CHECK(reader.read_file(target_path, saved));
    CHECK_EQ(saved, std::string("durable-deferred-snapshot"));

    std::filesystem::remove_all(root);
}

TEST_CASE(persistence_store_ignores_corrupt_retry_journal)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
            "ecodrive_persistence_corrupt_retry_journal";
    const std::filesystem::path plugin_directory = root / "plugins";
    std::filesystem::create_directories(plugin_directory);
    const std::string module_path =
        (plugin_directory / "renamed-eco-plugin.dll").u8string();
    const std::string executable_path = (root / "ets2.exe").u8string();

    PersistenceStore path_helper(module_path, executable_path);
    const std::filesystem::path journal =
        native_path_from_utf8(path_helper.pending_journal_path());
    {
        std::ofstream corrupt(
            journal, std::ios::out | std::ios::trunc | std::ios::binary);
        corrupt << "ECDPSJ01\\x01";
    }
    PersistenceStore recovered(module_path, executable_path);
    CHECK_EQ(recovered.pending_snapshot_count(), 0u);

    // A structurally valid journal must still reject paths outside the two
    // persistence-owned filename families, even when they share the directory.
    const std::string out_of_scope_path = "ecodrive.cfg";
    const std::string payload = "must-not-overwrite-config";
    std::string out_of_scope_journal("ECDPSJ01", 8);
    const auto append_u32_test = [&out_of_scope_journal](std::uint32_t value)
    {
        for (unsigned shift = 0; shift < 32; shift += 8)
            out_of_scope_journal.push_back(
                static_cast<char>((value >> shift) & 0xffu));
    };
    const auto append_u64_test = [&out_of_scope_journal](std::uint64_t value)
    {
        for (unsigned shift = 0; shift < 64; shift += 8)
            out_of_scope_journal.push_back(
                static_cast<char>((value >> shift) & 0xffu));
    };
    append_u32_test(1u);
    append_u32_test(1u);
    append_u32_test(static_cast<std::uint32_t>(out_of_scope_path.size()));
    append_u64_test(static_cast<std::uint64_t>(payload.size()));
    out_of_scope_journal += out_of_scope_path;
    out_of_scope_journal += payload;
    {
        std::ofstream out_of_scope(
            journal, std::ios::out | std::ios::trunc | std::ios::binary);
        out_of_scope.write(
            out_of_scope_journal.data(),
            static_cast<std::streamsize>(out_of_scope_journal.size()));
    }
    PersistenceStore rejected(module_path, executable_path);
    CHECK_EQ(rejected.pending_snapshot_count(), 0u);

    std::filesystem::remove_all(root);
}

TEST_CASE(persistence_store_retries_pending_snapshots_in_stable_path_order)
{
    PersistenceStore store("C:\\plugins\\renamed.dll", "C:\\ets2.exe");
    store.remember_pending_snapshot("z-profile.dat", "older");
    store.remember_pending_snapshot("a-profile.dat", "first");
    store.remember_pending_snapshot("z-profile.dat", "latest");

    std::string pending;
    CHECK(store.read_pending_snapshot("z-profile.dat", pending));
    CHECK_EQ(pending, std::string("latest"));
    CHECK_EQ(store.pending_snapshot_count(), 2u);

    std::vector<std::string> attempts;
    const std::size_t saved = store.retry_pending_snapshots(
        [&attempts](const std::string& path, const std::string&)
        {
            attempts.push_back(path);
            return path == "z-profile.dat";
        });
    CHECK_EQ(saved, 1u);
    CHECK_EQ(attempts.size(), 2u);
    CHECK_EQ(attempts[0], std::string("a-profile.dat"));
    CHECK_EQ(attempts[1], std::string("z-profile.dat"));
    CHECK_EQ(store.pending_snapshot_count(), 1u);
    CHECK(!store.read_pending_snapshot("z-profile.dat", pending));
    CHECK(store.read_pending_snapshot("a-profile.dat", pending));
    CHECK_EQ(pending, std::string("first"));
}

TEST_CASE(persistence_store_newer_save_cannot_be_overwritten_by_concurrent_deferred_retry)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() /
            "ecodrive_persistence_retry_order";
    std::filesystem::create_directories(root);

    PersistenceStore store(
        (root / "renamed-plugin.dll").u8string(),
        (root / "ets2.exe").u8string());
    const std::string target_utf8 =
        store.learning_path_for_id("persistence-retry-order-profile");
    const std::filesystem::path target =
        native_path_from_utf8(target_utf8);
    {
        std::ofstream initial(target, std::ios::out | std::ios::trunc | std::ios::binary);
        initial << "initial";
    }
    store.remember_pending_snapshot(target_utf8, "older-deferred-snapshot");

    std::mutex gate_mutex;
    std::condition_variable gate_changed;
    bool retry_writer_entered = false;
    bool release_retry_writer = false;
    bool save_attempted = false;
    std::size_t retry_saved = 0;
    bool newer_save_succeeded = false;

    std::thread retry_thread([&]
    {
        retry_saved = store.retry_pending_snapshots(
            [&](const std::string& path, const std::string& contents)
            {
                {
                    std::unique_lock<std::mutex> lock(gate_mutex);
                    retry_writer_entered = true;
                    gate_changed.notify_all();
                    gate_changed.wait(lock, [&] { return release_retry_writer; });
                }

                std::ofstream output(
                    native_path_from_utf8(path),
                    std::ios::out | std::ios::trunc | std::ios::binary);
                output.write(
                    contents.data(), static_cast<std::streamsize>(contents.size()));
                output.close();
                return output.good();
            });
    });

    bool retry_entered = false;
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        retry_entered = gate_changed.wait_for(
            lock, std::chrono::seconds(5),
            [&] { return retry_writer_entered; });
    }
    CHECK(retry_entered);
    if (!retry_entered)
    {
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            release_retry_writer = true;
        }
        gate_changed.notify_all();
        retry_thread.join();
        std::filesystem::remove_all(root);
        return;
    }

    std::thread save_thread([&]
    {
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            save_attempted = true;
        }
        gate_changed.notify_all();
        newer_save_succeeded =
            store.save_snapshot(target_utf8, "newer-direct-snapshot");
    });

    bool newer_save_started = false;
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        newer_save_started = gate_changed.wait_for(
            lock, std::chrono::seconds(5),
            [&] { return save_attempted; });
    }
    CHECK(newer_save_started);
    // Give the competing save a chance to enter its transaction before the
    // older retry writer is released.
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        release_retry_writer = true;
    }
    gate_changed.notify_all();

    retry_thread.join();
    save_thread.join();

    CHECK_EQ(retry_saved, 1u);
    CHECK(newer_save_succeeded);
    CHECK_EQ(store.pending_snapshot_count(), 0u);

    std::string final_snapshot;
    CHECK(store.read_file(target_utf8, final_snapshot));
    CHECK_EQ(final_snapshot, std::string("newer-direct-snapshot"));

    std::filesystem::remove_all(root);
}

TEST_CASE(file_logger_buffers_info_flushes_warnings_rotates_and_flushes_on_close)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_file_logger_rotation";
    std::filesystem::create_directories(root);
    const std::filesystem::path path = root / "ecodrive.log";
    const std::string path_utf8 = path.u8string();
    const std::uint64_t maximum_bytes = 512;

    FileLogger logger;
    CHECK(logger.open(path_utf8, maximum_bytes));
    CHECK(logger.is_open());
    CHECK_EQ(logger.buffered_message_count(), 0u);

    CHECK(logger.write("one informational record"));
    CHECK_EQ(logger.buffered_message_count(), 1u);
    CHECK(logger.write("urgent warning record", FileLogSeverity::warning));
    CHECK_EQ(logger.buffered_message_count(), 0u);

    for (int i = 0; i < 40; ++i)
        CHECK(logger.write(
            "repeated diagnostic record large enough to exercise bounded rotation"));

    CHECK(std::filesystem::exists(path.string() + ".previous"));
    CHECK(logger.bytes_written() <= maximum_bytes);
    CHECK(std::filesystem::file_size(path) <= maximum_bytes);
    CHECK(std::filesystem::file_size(path.string() + ".previous") <= maximum_bytes);

    logger.close();
    CHECK(!logger.is_open());

    std::ifstream current_file(path, std::ios::binary);
    const std::string current(
        (std::istreambuf_iterator<char>(current_file)),
        std::istreambuf_iterator<char>());
    CHECK(current.find("Telemetry Log Closed") != std::string::npos);
    CHECK(std::filesystem::file_size(path) <= maximum_bytes);
    current_file.close();

    std::filesystem::remove_all(root);
}

TEST_CASE(file_logger_rotation_failure_preserves_active_log_and_previous_backup)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_file_logger_rotation_failure";
    std::filesystem::create_directories(root);
    const std::filesystem::path path = root / "ecodrive.log";
    const std::filesystem::path previous = root / "ecodrive.log.previous";
    const std::string current_contents(180, 'L');
    {
        std::ofstream current(path, std::ios::binary);
        current << current_contents;
    }
    std::filesystem::create_directories(previous);
    {
        std::ofstream sentinel(previous / "sentinel.txt", std::ios::binary);
        sentinel << "previous-backup-must-survive";
    }

    FileLogger logger;
    CHECK(!logger.open(path.u8string(), 128));
    // A failed initial open must not leave the logger active, even though
    // rotate_locked() safely reopens the original file after the rename fails.
    CHECK(!logger.is_open());
    {
        std::ifstream current(path, std::ios::binary);
        const std::string actual(
            (std::istreambuf_iterator<char>(current)),
            std::istreambuf_iterator<char>());
        CHECK_EQ(actual, current_contents);
    }
    {
        std::ifstream sentinel(previous / "sentinel.txt", std::ios::binary);
        const std::string actual(
            (std::istreambuf_iterator<char>(sentinel)),
            std::istreambuf_iterator<char>());
        CHECK_EQ(actual, std::string("previous-backup-must-survive"));
    }
    CHECK(!logger.last_error().empty());
    logger.close();
    CHECK(!logger.is_open());

    std::filesystem::remove_all(root);
}

TEST_CASE(file_logger_rejects_oversized_entry_without_exceeding_cap)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_file_logger_oversized_entry";
    std::filesystem::create_directories(root);
    const std::filesystem::path path = root / "ecodrive.log";
    constexpr std::uint64_t maximum_bytes = 128;

    FileLogger logger;
    CHECK(logger.open(path.u8string(), maximum_bytes));
    const std::uint64_t before = logger.bytes_written();
    const std::string oversized(maximum_bytes, 'x');
    CHECK(!logger.write(oversized.c_str()));
    CHECK_EQ(logger.bytes_written(), before);
    CHECK(logger.bytes_written() <= maximum_bytes);
    CHECK(!logger.last_error().empty());
    logger.close();
    CHECK(std::filesystem::file_size(path) <= maximum_bytes);

    std::filesystem::remove_all(root);
}

TEST_CASE(file_logger_appends_existing_log_and_flushes_info_batch)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_file_logger_append";
    std::filesystem::create_directories(root);
    const std::filesystem::path path = root / "ecodrive.log";
    {
        std::ofstream existing(path, std::ios::binary);
        existing << "existing session record\\n";
    }

    FileLogger logger;
    CHECK(logger.open(path.u8string(), 4096));
    CHECK_EQ(logger.buffered_message_count(), 0u);
    for (int i = 0; i < 15; ++i)
    {
        CHECK(logger.write("buffered informational record"));
        CHECK_EQ(logger.buffered_message_count(), static_cast<std::size_t>(i + 1));
    }
    CHECK(logger.write("sixteenth informational record"));
    CHECK_EQ(logger.buffered_message_count(), 0u);
    logger.close();

    std::ifstream input(path, std::ios::binary);
    const std::string contents(
        (std::istreambuf_iterator<char>(input)),
        std::istreambuf_iterator<char>());
    CHECK(contents.find("existing session record") != std::string::npos);
    CHECK(contents.find("Telemetry Log Initialized") != std::string::npos);
    CHECK(contents.find("sixteenth informational record") != std::string::npos);
    CHECK(contents.find("Telemetry Log Closed") != std::string::npos);
    CHECK(!std::filesystem::exists(path.string() + ".previous"));
    input.close();

    std::filesystem::remove_all(root);
}

TEST_CASE(file_logger_rotates_to_fit_the_shutdown_marker_at_the_size_boundary)
{
    const std::filesystem::path root =
        std::filesystem::temp_directory_path() / "ecodrive_file_logger_shutdown_boundary";
    std::filesystem::create_directories(root);
    const std::filesystem::path path = root / "ecodrive.log";

    FileLogger logger;
    CHECK(logger.open(path.u8string(), 128));
    CHECK(logger.write(std::string(70, 'x').c_str()));
    logger.close();

    CHECK(std::filesystem::exists(path.string() + ".previous"));
    CHECK(std::filesystem::file_size(path) <= 128u);
    CHECK(std::filesystem::file_size(path.string() + ".previous") <= 128u);
    std::ifstream current(path, std::ios::binary);
    const std::string current_contents(
        (std::istreambuf_iterator<char>(current)),
        std::istreambuf_iterator<char>());
    CHECK(current_contents.find("Telemetry Log Closed") != std::string::npos);
    current.close();

    std::filesystem::remove_all(root);
}

TEST_CASE(adaptive_learner_observation_waits_for_the_target_gear)
{
    AdaptiveLearner learner;
    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);

    for (int i = 0; i < 130; ++i)
        learner.on_speed_update(39.9f, 1200.0f, 5, false, {});

    CHECK(learner.is_observation_pending());

    // The first target-gear frame establishes the real post-shift baseline;
    // only subsequent target-gear intervals count toward the observation.
    learner.on_speed_update(39.9f, 1200.0f, 6, false, {});
    for (int i = 0; i < 119; ++i)
        learner.on_speed_update(39.9f, 1200.0f, 6, false, {});

    CHECK(learner.is_observation_pending());
    learner.on_speed_update(39.9f, 1200.0f, 6, false, {});
    CHECK(!learner.is_observation_pending());
}

TEST_CASE(adaptive_learner_finishes_early_when_leaving_acknowledged_target_gear)
{
    AdaptiveLearner learner;
    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
    learner.mark_shift_acknowledged(4.0f);

    for (int i = 0; i < 10; ++i)
        learner.on_speed_update(39.9f, 1200.0f, 6, false, {}, 1.0f);
    CHECK(learner.is_observation_pending());

    // A load/brake/retarder or driver downshift leaves gear 6. Finish from
    // the last valid target-gear sample so the observation cannot resume
    // hours later if the truck revisits gear 6.
    learner.on_speed_update(39.8f, 1150.0f, 5, false, {}, 1.0f);
    CHECK(!learner.is_observation_pending());

    const auto& trained = learner.learning_for(5, 6, 0.8f, -0.02f);
    CHECK_EQ(trained.attempts, 1u);
    CHECK_EQ(trained.successful, 0u);
    const auto completed = learner.take_completed_observations();
    CHECK_EQ(completed.size(), 1u);
    CHECK_NEAR(completed[0].speed_loss, 0.1f, 0.001f);

    // A different gear pair can immediately begin learning.
    learner.start_observation(6, 7, 39.8f, 0.8f, -0.02f);
    CHECK(learner.is_observation_pending());
}

TEST_CASE(adaptive_learner_zero_elapsed_sample_cannot_corrupt_saved_speed_rate)
{
    AdaptiveLearner learner;
    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
    learner.mark_shift_acknowledged(2.0f);

    // A duplicate/zero-duration frame has a large speed delta. It is not a
    // valid rate sample, but it must update the baseline for the next frame.
    learner.on_speed_update(39.0f, 1200.0f, 6, false, {}, 0.0f);
    for (int i = 0; i < 120; ++i)
        learner.on_speed_update(39.0f, 1200.0f, 6, false, {}, 1.0f);

    CHECK(!learner.is_observation_pending());
    const auto& trained = learner.learning_for(5, 6, 0.8f, -0.02f);
    CHECK_EQ(trained.attempts, 1u);
    CHECK(std::isfinite(trained.average_post_speed_delta));
    CHECK(trained.average_post_speed_delta >= -0.5f);
    CHECK(trained.average_post_speed_delta <= 0.5f);

    std::stringstream saved;
    CHECK(learner.save_to_stream(saved));
    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(saved));
    const auto& restored_training = restored.learning_for(5, 6, 0.8f, -0.02f);
    CHECK_EQ(restored_training.attempts, 1u);
    CHECK(restored_training.average_post_speed_delta >= -0.5f);
    CHECK(restored_training.average_post_speed_delta <= 0.5f);
}


TEST_CASE(adaptive_learner_persistence_round_trips_trained_buckets)
{
    AdaptiveLearner original;
    for (int i = 0; i < 5; ++i)
    {
        original.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        original.finish_observation(39.6f, 1300.0f, false, false, {});
    }

    std::stringstream saved;
    CHECK(original.has_data());
    CHECK(original.save_to_stream(saved));

    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(saved));
    CHECK(restored.has_data());
    CHECK_NEAR(
        restored.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        original.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        0.001f);
}

TEST_CASE(adaptive_learner_persistence_rejects_unknown_file_versions)
{
    AdaptiveLearner learner;
    std::stringstream invalid("ECODRIVE_LEARNING 99\n");
    CHECK(!learner.load_from_stream(invalid));
    CHECK(!learner.has_data());
}


TEST_CASE(adaptive_learner_persistence_rejects_corrupt_rows_without_erasing_current_data)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(39.6f, 1300.0f, false, false, {});
    }
    CHECK(learner.has_data());
    const float expected_floor =
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f);

    const char* corrupt_profiles[] =
    {
        "ECODRIVE_LEARNING 1\nnot-a-record\n",
        "ECODRIVE_LEARNING 1\n999999 3 2 0.1 1200\n",
        "ECODRIVE_LEARNING 1\n0 3 2 -1.0 1200\n",
        "ECODRIVE_LEARNING 1\n0 3 2 0.1 1200 trailing\n",
        "ECODRIVE_LEARNING 1\n0 0 0 0.1 1200\n"
    };

    for (const char* profile : corrupt_profiles)
    {
        std::istringstream input(profile);
        CHECK(!learner.load_from_stream(input));
        CHECK(learner.has_data());
        CHECK_NEAR(
            learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
            expected_floor,
            0.001f);
    }
}

TEST_CASE(adaptive_learner_recovers_valid_buckets_around_corrupt_and_duplicate_rows)
{
    AdaptiveLearner learner;
    std::istringstream input(
        "ECODRIVE_LEARNING 1\n"
        "broken-first-row\n"
        "0 5 4 0.1 1300\n"
        "not-a-record\n"
        "1 4 3 -0.1 1250\n"
        "2 3 2 0.2 1320\n"
        "2 9 8 0.3 1300\n"
        "999999 3 2 0.1 1300\n"
        "3 4 3 0.1\n");

    CHECK(learner.load_from_stream(input));
    CHECK(learner.has_data());
    CHECK_EQ(learner.total_observations(), 8u);
    CHECK(learner.last_load_report().header_valid);
    CHECK_EQ(learner.last_load_report().rows_seen, 8u);
    CHECK_EQ(learner.last_load_report().retained_records, 2u);
    CHECK_EQ(learner.last_load_report().rejected_records, 6u);
    CHECK(learner.last_load_report().needs_sanitization());

    std::stringstream sanitized;
    CHECK(learner.save_to_stream(sanitized));
    const std::string sanitized_text = sanitized.str();
    CHECK_EQ(
        static_cast<std::size_t>(std::count(
            sanitized_text.begin(), sanitized_text.end(), '\n')),
        3u);

    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(sanitized));
    CHECK_EQ(restored.total_observations(), 8u);
    CHECK_EQ(restored.last_load_report().retained_records, 2u);
}

TEST_CASE(adaptive_learner_recovers_mixed_v3_rows_without_losing_context_fields)
{
    AdaptiveLearner original;
    AdaptiveLearner::ShiftContext context;
    context.rpm_before = 1280.0f;
    context.grade_percent = 3.5f;
    context.cruise_target_mps = 22.0f;
    context.brake = 0.0f;
    context.clutch = 0.0f;
    context.retarder_level = 1;

    original.start_observation(2, 3, 30.0f, 0.5f, 0.0f, 12000.0f, context);
    original.finish_observation(29.8f, 1320.0f, false, false, {});
    original.start_observation(3, 4, 30.0f, 0.5f, 0.0f, 25000.0f, context);
    original.finish_observation(29.6f, 1360.0f, false, false, {});

    std::stringstream serialized;
    CHECK(original.save_to_stream(serialized));
    std::istringstream saved(serialized.str());
    std::string header;
    std::string first_bucket;
    std::string second_bucket;
    CHECK(static_cast<bool>(std::getline(saved, header)));
    CHECK(static_cast<bool>(std::getline(saved, first_bucket)));
    CHECK(static_cast<bool>(std::getline(saved, second_bucket)));
    CHECK(header == "ECODRIVE_LEARNING 3");
    CHECK(!first_bucket.empty());
    CHECK(!second_bucket.empty());

    std::stringstream mixed;
    mixed << header << '\n'
          << first_bucket << '\n'
          << "truncated-v3-row 1 2\n"
          << second_bucket << '\n';

    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(mixed));
    CHECK_EQ(restored.total_observations(), 2u);
    CHECK_EQ(restored.last_load_report().rows_seen, 3u);
    CHECK_EQ(restored.last_load_report().retained_records, 2u);
    CHECK_EQ(restored.last_load_report().rejected_records, 1u);

    std::stringstream sanitized;
    CHECK(restored.save_to_stream(sanitized));
    CHECK(sanitized.str().find("ECODRIVE_LEARNING 3") == 0);
    AdaptiveLearner round_trip;
    CHECK(round_trip.load_from_stream(sanitized));
    CHECK_EQ(round_trip.total_observations(), 2u);
}

TEST_CASE(adaptive_learner_all_invalid_rows_preserve_existing_profile)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(39.6f, 1300.0f, false, false, {});
    }
    const float expected_floor =
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f);
    const std::uint64_t expected_observations = learner.total_observations();

    std::istringstream invalid_header("ECODRIVE_LEARNING 99\n");
    CHECK(!learner.load_from_stream(invalid_header));
    CHECK(!learner.last_load_report().header_valid);
    CHECK_EQ(learner.total_observations(), expected_observations);

    std::istringstream all_invalid(
        "ECODRIVE_LEARNING 3\n"
        "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n"
        "999999 3 2 0.1 1200\n");
    CHECK(!learner.load_from_stream(all_invalid));
    CHECK_EQ(learner.total_observations(), expected_observations);
    CHECK_NEAR(
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        expected_floor,
        0.001f);
    CHECK_EQ(learner.last_load_report().retained_records, 0u);
    CHECK_EQ(learner.last_load_report().rejected_records, 2u);
}

TEST_CASE(adaptive_learner_observation_duration_scales_with_elapsed_time)
{
    AdaptiveLearner learner;
    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);

    // Ignore the interval that led to the first target-gear sample.
    learner.on_speed_update(39.9f, 1200.0f, 6, false, {}, 0.5f);
    for (int i = 0; i < 239; ++i)
        learner.on_speed_update(39.9f, 1200.0f, 6, false, {}, 0.5f);

    CHECK(learner.is_observation_pending());
    learner.on_speed_update(39.9f, 1200.0f, 6, false, {}, 0.5f);
    CHECK(!learner.is_observation_pending());
}

TEST_CASE(adaptive_learner_raises_floor_after_five_consistent_failed_shift_observations)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(39.6f, 1300.0f, false, false, {});
    }

    const float floor =
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1000.0f);
    CHECK_NEAR(floor, 1150.0f, 0.001f);
}

TEST_CASE(adaptive_learner_lowers_floor_after_five_consistent_successful_shift_observations)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(40.0f, 1300.0f, false, false, {});
    }

    const float floor =
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1000.0f);
    CHECK_NEAR(floor, 950.0f, 0.001f);
}

TEST_CASE(adaptive_learner_requires_five_successful_observations_before_lowering_floor)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 4; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(40.0f, 1300.0f, false, false, {});
    }

    const float floor =
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1000.0f);
    CHECK_NEAR(floor, 1050.0f, 0.001f);
}

TEST_CASE(adaptive_learner_keeps_load_and_speed_trend_buckets_separate)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.2f, 0.0f);
        learner.finish_observation(39.5f, 1300.0f, false, false, {});
    }

    const float trained_bucket =
        learner.calculate_cruise_rpm_floor(5, 0.0f, 0.2f, 1000.0f);
    const float different_bucket =
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1000.0f);

    CHECK_NEAR(trained_bucket, 1100.0f, 0.001f);
    CHECK_NEAR(different_bucket, 1050.0f, 0.001f);
}

TEST_CASE(adaptive_learner_cancel_and_reset_discard_pending_observations)
{
    AdaptiveLearner learner;
    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
    learner.cancel_observation();

    CHECK(!learner.is_observation_pending());
    learner.finish_observation(39.0f, 1200.0f, false, false, {});
    CHECK_NEAR(
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        1100.0f,
        0.001f);

    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
    learner.reset();
    CHECK(!learner.is_observation_pending());
}

TEST_CASE(adaptive_learner_rejects_invalid_observation_data)
{
    AdaptiveLearner learner;
    learner.start_observation(0, 1, 40.0f, 0.8f, 0.0f);
    CHECK(!learner.is_observation_pending());

    learner.start_observation(5, 7, 40.0f, 0.8f, 0.0f);
    CHECK(!learner.is_observation_pending());

    learner.start_observation(
        5, 6, std::numeric_limits<float>::quiet_NaN(), 0.8f, 0.0f);
    CHECK(!learner.is_observation_pending());

    learner.start_observation(5, 6, 40.0f, 0.8f, 0.0f);
    learner.finish_observation(
        std::numeric_limits<float>::quiet_NaN(), 1200.0f, false, false, {});
    CHECK(!learner.is_observation_pending());
}

TEST_CASE(adaptive_learner_rejects_rpm_above_truck_limit)
{
    AdaptiveLearner learner;
    learner.start_observation(1, 2, 20.0f, 0.8f, 0.0f);

    // A completed shift at an impossible RPM must be discarded, not trained
    // as a very poor result that permanently raises the economy floor.
    for (int i = 0; i < 240; ++i)
        learner.on_speed_update(19.9f, 14174.0f, 2, false, {});

    CHECK(!learner.is_observation_pending());
    CHECK(!learner.has_data());

    // A normal observation remains eligible.
    learner.start_observation(1, 2, 20.0f, 0.8f, 0.0f);
    for (int i = 0; i < 240; ++i)
        learner.on_speed_update(19.9f, 1300.0f, 2, false, {});
    CHECK(learner.has_data());
}

TEST_CASE(adaptive_learner_prunes_saved_buckets_above_current_truck_limit)
{
    AdaptiveLearner legacy_profile;
    legacy_profile.start_observation(1, 2, 20.0f, 0.8f, 0.0f);
    legacy_profile.finish_observation(
        19.9f, 14174.0f, false, false, {}, 20000.0f);
    CHECK(legacy_profile.has_data());

    std::stringstream saved;
    CHECK(legacy_profile.save_to_stream(saved));

    AdaptiveLearner loaded;
    CHECK(loaded.load_from_stream(saved));
    CHECK(loaded.has_data());

    CHECK_EQ(loaded.discard_observations_above_rpm(2300.0f), 1u);
    CHECK(!loaded.has_data());

    // Buckets within the configured engine limit are retained.
    AdaptiveLearner normal_profile;
    normal_profile.start_observation(1, 2, 20.0f, 0.8f, 0.0f);
    normal_profile.finish_observation(
        19.9f, 1800.0f, false, false, {});
    CHECK_EQ(normal_profile.discard_observations_above_rpm(2300.0f), 0u);
    CHECK(normal_profile.has_data());
}


TEST_CASE(adaptive_learner_prunes_v2_peak_rpm_even_when_average_is_safe)
{
    std::stringstream profile;
    profile
        << "ECODRIVE_LEARNING 2\n"
        << "0 4 3 0.05 1500 1200 20 0.6 20000 0 1.0 22.0 0.0 0.0 0.0 0.0 2.0 0.01 1000 2400\n"
        << "1 5 4 0.05 2500 1200 20 0.6 20000 0 1.0 22.0 0.0 0.0 0.0 0.0 2.0 0.01 1000 2600\n"
        << "2 6 6 0.05 1500 1200 20 0.6 20000 0 1.0 22.0 0.0 0.0 0.0 0.0 2.0 0.01 1000 1800\n";

    AdaptiveLearner learner;
    CHECK(learner.load_from_stream(profile));
    CHECK_EQ(learner.total_observations(), 15ull);
    CHECK_EQ(learner.discard_observations_above_rpm(2300.0f), 2u);
    CHECK_EQ(learner.total_observations(), 6ull);
}

TEST_CASE(adaptive_learner_prunes_v3_peak_rpm_and_preserves_legacy_v1_without_peak)
{
    std::stringstream modern_profile;
    modern_profile
        << "ECODRIVE_LEARNING 3\n"
        << "0 4 3 0.05 1500 1200 20 0.6 20000 0 1.0 22.0 0.0 0.0 0.0 0.0 2.0 0.01 1000 2400 0.03 100 0.8 0.8 1700000000\n"
        << "1 5 4 0.05 1500 1200 20 0.6 20000 0 1.0 22.0 0.0 0.0 0.0 0.0 2.0 0.01 1000 1800 0.03 100 0.8 0.8 1700000000\n";
    AdaptiveLearner modern;
    CHECK(modern.load_from_stream(modern_profile));
    CHECK_EQ(modern.discard_observations_above_rpm(2300.0f), 1u);
    CHECK_EQ(modern.total_observations(), 5ull);

    std::stringstream legacy_profile;
    legacy_profile << "ECODRIVE_LEARNING 1\n0 4 3 0.05 1500\n";
    AdaptiveLearner legacy;
    CHECK(legacy.load_from_stream(legacy_profile));
    CHECK_EQ(legacy.discard_observations_above_rpm(2300.0f), 0u);
    CHECK_EQ(legacy.total_observations(), 4ull);
}

// -----------------------------------------------------------------------------
// Trip distance, timing, fuel and shift statistics.
// -----------------------------------------------------------------------------

TEST_CASE(trip_tracker_counts_forward_reverse_drive_and_neutral_coast)
{
    TripTracker tracker;
    tracker.on_rpm_sample(1000.0f, 10.0f, 3, 0.5f);
    // Reverse is represented by a negative gear, independent of signed speed.
    tracker.on_rpm_sample(900.0f, -10.0f, -1, 0.5f);
    tracker.on_rpm_sample(0.0f, -10.0f, 0, 0.5f);

    const auto& metrics = tracker.metrics();
    CHECK_NEAR(metrics.distance_meters, 7.5f, 0.001f);
    CHECK_NEAR(metrics.drive_time_seconds, 0.5f, 0.001f);
    CHECK_NEAR(metrics.coast_time_seconds, 0.25f, 0.001f);
    CHECK_EQ(metrics.rpm_sample_count, 2ull);
    CHECK_NEAR(metrics.rpm_sample_sum, 1900.0, 0.001);

    const auto& session = tracker.session_metrics();
    CHECK_NEAR(session.drive_time_seconds, 0.5f, 0.001f);
    CHECK_NEAR(session.coast_time_seconds, 0.25f, 0.001f);
    CHECK_EQ(session.rpm_sample_count, 2ull);
}

TEST_CASE(trip_tracker_applies_live_map_scale_to_distance_and_simulated_time)
{
    TripTracker tracker;
    tracker.on_rpm_sample(1000.0f, 10.0f, 3, 0.5f, 18.0f);

    // 250 ms is the existing maximum real-time integration interval:
    // distance and simulated drive time both use the SCS 18x map scale.
    CHECK_NEAR(tracker.metrics().distance_meters, 45.0f, 0.001f);
    CHECK_NEAR(tracker.metrics().drive_time_seconds, 4.5f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().distance_meters, 45.0f, 0.001f);
}

TEST_CASE(trip_tracker_falls_back_to_one_to_one_for_invalid_map_scale)
{
    TripTracker tracker;
    tracker.on_rpm_sample(
        1000.0f, 10.0f, 3, 0.5f,
        std::numeric_limits<float>::quiet_NaN());
    CHECK_NEAR(tracker.metrics().distance_meters, 2.5f, 0.001f);
}

TEST_CASE(trip_tracker_ignores_invalid_sample_durations_and_non_finite_telemetry)
{
    TripTracker tracker;
    tracker.on_rpm_sample(1000.0f, 10.0f, 3, 0.0f);
    tracker.on_rpm_sample(1000.0f, 10.0f, 3, -0.5f);
    tracker.on_rpm_sample(
        1000.0f, 10.0f, 3, std::numeric_limits<float>::quiet_NaN());
    tracker.on_rpm_sample(
        1000.0f, std::numeric_limits<float>::infinity(), 3, 0.5f);

    CHECK_NEAR(tracker.metrics().distance_meters, 0.0f, 0.001f);
    CHECK_NEAR(tracker.metrics().drive_time_seconds, 0.0f, 0.001f);
    CHECK_EQ(tracker.metrics().rpm_sample_count, 0ull);
}

TEST_CASE(trip_tracker_caps_long_frame_pauses_before_integrating_distance)
{
    TripTracker tracker;
    tracker.on_rpm_sample(1000.0f, 10.0f, 3, 0.9f);
    tracker.on_rpm_sample(1100.0f, 20.0f, 3, 10.0f);

    // Both samples are limited to 250 ms so a stale speed after a pause
    // cannot generate a large fictitious distance or drive time.
    CHECK_NEAR(tracker.metrics().distance_meters, 7.5f, 0.001f);
    CHECK_NEAR(tracker.metrics().drive_time_seconds, 0.5f, 0.001f);
    CHECK_EQ(tracker.metrics().rpm_sample_count, 2ull);
}

TEST_CASE(trip_tracker_does_not_add_invalid_rpm_to_average)
{
    TripTracker tracker;
    tracker.on_rpm_sample(
        std::numeric_limits<float>::quiet_NaN(), 10.0f, 3, 0.5f);

    CHECK_NEAR(tracker.metrics().distance_meters, 2.5f, 0.001f);
    CHECK_NEAR(tracker.metrics().drive_time_seconds, 0.25f, 0.001f);
    CHECK_EQ(tracker.metrics().rpm_sample_count, 0ull);
}

TEST_CASE(trip_tracker_counts_fuel_drops_between_change_only_or_sparse_samples)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point{};

    TripTracker tracker;
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(99.997f, start + std::chrono::seconds(1));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    CHECK_EQ(tracker.metrics().fuel_sample_count, 1ull);
    CHECK_NEAR(tracker.metrics().current_fuel, 99.997f, 0.0001f);

    tracker.on_fuel_sample(99.897f, start + std::chrono::seconds(59));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);

    tracker.on_fuel_sample(99.50f, start + std::chrono::seconds(60));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.50f, 0.001f);
    CHECK_NEAR(tracker.metrics().last_fuel_delta, 0.50f, 0.001f);
    CHECK_EQ(tracker.metrics().fuel_sample_count, 2ull);

    tracker.on_fuel_sample(150.0f, start + std::chrono::seconds(120));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.50f, 0.001f);
    CHECK_NEAR(tracker.metrics().last_fuel_delta, -50.50f, 0.001f);
    tracker.on_fuel_sample(149.70f, start + std::chrono::seconds(180));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.80f, 0.001f);
}

TEST_CASE(trip_tracker_samples_fuel_once_per_minute_not_per_frame)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point{};
    TripTracker tracker;
    tracker.on_fuel_sample(100.0f, start);

    tracker.on_fuel_sample(99.997f, start + std::chrono::seconds(20));
    tracker.on_fuel_sample(99.90f, start + std::chrono::seconds(30));
    tracker.on_fuel_sample(99.80f, start + std::chrono::milliseconds(59999));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    CHECK_EQ(tracker.metrics().fuel_sample_count, 1ull);

    tracker.on_fuel_sample(99.70f, start + std::chrono::seconds(60));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.30f, 0.001f);
    CHECK_EQ(tracker.metrics().fuel_sample_count, 2ull);

    tracker.on_fuel_sample(99.60f, start + std::chrono::seconds(90));
    tracker.on_fuel_sample(99.50f, start + std::chrono::seconds(119));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.30f, 0.001f);
    tracker.on_fuel_sample(99.40f, start + std::chrono::seconds(120));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.60f, 0.001f);
    CHECK_NEAR(
        tracker.session_metrics().fuel_consumed,
        tracker.metrics().fuel_consumed, 0.001f);
}

TEST_CASE(trip_tracker_rebases_fuel_after_vehicle_change_without_clearing_session_totals)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point{};
    TripTracker tracker;
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(99.8f, start + std::chrono::seconds(60));
    tracker.on_rpm_sample(1200.0f, 10.0f, 4, 0.25f);

    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.2f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.2f, 0.001f);
    const float distance_before_swap = tracker.session_metrics().distance_meters;

    tracker.reset_fuel_baseline();
    tracker.on_fuel_sample(35.0f, start + std::chrono::seconds(61));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.2f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.2f, 0.001f);
    CHECK_NEAR(tracker.metrics().initial_fuel, 35.0f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().current_fuel, 35.0f, 0.001f);

    tracker.on_fuel_sample(34.7f, start + std::chrono::seconds(120));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.2f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.2f, 0.001f);
    tracker.on_fuel_sample(34.7f, start + std::chrono::seconds(121));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.5f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.5f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().distance_meters, distance_before_swap, 0.001f);
}

TEST_CASE(trip_tracker_ignores_invalid_fuel_without_corrupting_minute_baseline)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point{};
    TripTracker tracker;
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(std::numeric_limits<float>::quiet_NaN(), start + std::chrono::seconds(20));
    tracker.on_fuel_sample(std::numeric_limits<float>::infinity(), start + std::chrono::seconds(30));
    tracker.on_fuel_sample(-1.0f, start + std::chrono::seconds(40));
    CHECK_NEAR(tracker.metrics().current_fuel, 100.0f, 0.001f);
    CHECK_EQ(tracker.metrics().fuel_sample_count, 1ull);

    tracker.on_fuel_sample(99.8f, start + std::chrono::seconds(60));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.2f, 0.001f);
    CHECK_NEAR(tracker.metrics().current_fuel, 99.8f, 0.001f);
    CHECK_EQ(tracker.metrics().fuel_sample_count, 2ull);
}

TEST_CASE(trip_tracker_job_and_session_fuel_cadence_reset_independently)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point{};
    TripTracker tracker;
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(99.8f, start + std::chrono::seconds(60));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.2f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.2f, 0.001f);

    tracker.reset_job();
    tracker.on_fuel_sample(99.7f, start + std::chrono::seconds(61));
    CHECK_NEAR(tracker.metrics().initial_fuel, 99.7f, 0.001f);
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);

    tracker.on_fuel_sample(99.5f, start + std::chrono::seconds(120));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.5f, 0.001f);
    tracker.on_fuel_sample(99.4f, start + std::chrono::seconds(121));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.3f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.5f, 0.001f);
}

TEST_CASE(trip_tracker_counts_multi_step_shift_purposes)
{
    TripTracker tracker;
    tracker.on_shift_confirmed(ShiftPurpose::automatic, 3, 6);
    tracker.on_shift_confirmed(ShiftPurpose::brake_downshift, 6, 4);
    tracker.on_shift_confirmed(ShiftPurpose::cruise_economy, 6, 7);
    tracker.on_shift_confirmed(ShiftPurpose::neutralize, 7, 0);
    tracker.on_shift_confirmed(ShiftPurpose::restore, 0, 1);

    const auto& metrics = tracker.metrics();
    CHECK_EQ(metrics.total_shifts, 8u);
    CHECK_EQ(metrics.automatic_upshifts, 3u);
    CHECK_EQ(metrics.automatic_downshifts, 2u);
    CHECK_EQ(metrics.cruise_economy_shifts, 1u);
    CHECK_EQ(metrics.neutral_coasts, 1u);
    CHECK_EQ(metrics.restore_shifts, 1u);

    std::vector<std::string> messages;
    tracker.log_report("Brand", "Truck", "id", 12,
        [&](const char* message) { messages.emplace_back(message); });

    const auto job_restore_line = std::find_if(
        messages.begin(), messages.end(),
        [](const std::string& message) {
            return message.find("EcoDrive: Shifts:") != std::string::npos;
        });
    CHECK(job_restore_line != messages.end());
    if (job_restore_line != messages.end())
        CHECK(job_restore_line->find("1 restore") != std::string::npos);

    const auto session_restore_line = std::find_if(
        messages.begin(), messages.end(),
        [](const std::string& message) {
            return message.find("EcoDrive Session:") != std::string::npos;
        });
    CHECK(session_restore_line != messages.end());
    if (session_restore_line != messages.end())
        CHECK(session_restore_line->find("(1 restore)") != std::string::npos);
}

TEST_CASE(trip_tracker_counts_coast_downshifts_as_automatic_downshifts)
{
    TripTracker tracker;
    tracker.on_shift_confirmed(ShiftPurpose::coast_downshift, 6, 4);
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_downshifts, 2u);
}

TEST_CASE(trip_tracker_keeps_session_totals_when_a_job_resets)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point{};
    TripTracker tracker;
    tracker.on_rpm_sample(1200.0f, 10.0f, 4, 0.5f);
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(99.8f, start + std::chrono::seconds(60));
    tracker.on_shift_confirmed(ShiftPurpose::automatic, 3, 4);

    CHECK_NEAR(tracker.metrics().distance_meters, 2.5f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().distance_meters, 2.5f, 0.001f);
    CHECK_EQ(tracker.metrics().total_shifts, 1u);
    CHECK_EQ(tracker.session_metrics().total_shifts, 1u);

    tracker.reset_job();
    CHECK_NEAR(tracker.metrics().distance_meters, 0.0f, 0.001f);
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    CHECK_EQ(tracker.metrics().total_shifts, 0u);
    CHECK_NEAR(tracker.session_metrics().distance_meters, 2.5f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.2f, 0.001f);
}

TEST_CASE(trip_tracker_session_only_report_omits_empty_job_section)
{
    TripTracker tracker;
    tracker.on_rpm_sample(1200.0f, 10.0f, 4, 0.5f);
    tracker.reset_job();

    std::vector<std::string> messages;
    tracker.log_report("Brand", "Truck", "id", 12,
        [&](const char* message) { messages.emplace_back(message); });

    bool found_session = false;
    bool found_empty_job = false;
    for (const std::string& message : messages)
    {
        if (message.find("EcoDrive Session:") != std::string::npos)
            found_session = true;
        if (message.find("Job Efficiency Report") != std::string::npos)
            found_empty_job = true;
    }

    CHECK(found_session);
    CHECK(!found_empty_job);
}

TEST_CASE(trip_tracker_ignores_unconfirmed_and_no_op_shifts)
{
    TripTracker tracker;
    tracker.on_shift_confirmed(ShiftPurpose::none, 3, 4);
    tracker.on_shift_confirmed(ShiftPurpose::automatic, 4, 4);

    CHECK_EQ(tracker.metrics().total_shifts, 0u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 0u);
    CHECK_EQ(tracker.metrics().automatic_downshifts, 0u);
}

TEST_CASE(trip_tracker_periodic_reports_use_elapsed_time_and_can_be_disabled)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point(std::chrono::seconds(10));
    TripTracker tracker;

    CHECK(!tracker.check_periodic_report(start, 5));
    CHECK(!tracker.check_periodic_report(start + std::chrono::minutes(4), 5));
    CHECK(tracker.check_periodic_report(start + std::chrono::minutes(5), 5));
    CHECK(!tracker.check_periodic_report(start + std::chrono::minutes(9), 5));
    CHECK(tracker.check_periodic_report(start + std::chrono::minutes(10), 5));
    CHECK(!tracker.check_periodic_report(start + std::chrono::minutes(20), 0));
}

TEST_CASE(trip_tracker_reset_clears_metrics_and_report_timer)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::time_point(std::chrono::seconds(10));
    TripTracker tracker;
    tracker.on_rpm_sample(1000.0f, 10.0f, 3, 0.5f);
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(99.8f, start + std::chrono::seconds(60));
    CHECK(!tracker.check_periodic_report(start, 1));

    tracker.reset();
    CHECK_NEAR(tracker.metrics().distance_meters, 0.0f, 0.001f);
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    CHECK_EQ(tracker.metrics().total_shifts, 0u);
    CHECK(!tracker.check_periodic_report(start + std::chrono::minutes(10), 1));

    // A full reset also restarts fuel accounting's minute timer.
    const auto new_trip_start = start + std::chrono::minutes(11);
    tracker.on_fuel_sample(40.0f, new_trip_start);
    tracker.on_fuel_sample(39.8f, new_trip_start + std::chrono::seconds(59));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    tracker.on_fuel_sample(39.7f, new_trip_start + std::chrono::seconds(60));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.3f, 0.001f);
}

// -----------------------------------------------------------------------------
// Coasting debounce, safety gates and recovery gear selection.
// -----------------------------------------------------------------------------

TEST_CASE(coasting_requires_the_configured_zero_throttle_debounce)
{
    Config config;
    config.coast_zero_throttle_delay_updates = 3;
    CoastingController coasting;

    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);
    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);
    CHECK(!coasting.should_start_coasting(
        false, 0, false, 0.0f, 6, 10.0f, config));

    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);
    CHECK(coasting.should_start_coasting(
        false, 0, false, 0.0f, 6, 10.0f, config));
}

TEST_CASE(coasting_zero_throttle_debounce_uses_fractional_elapsed_updates)
{
    Config config;
    config.coast_zero_throttle_delay_updates = 3;
    CoastingController coasting;

    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config, 1.25f);
    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config, 1.25f);
    CHECK(!coasting.should_start_coasting(
        false, 0.0f, false, 0.0f, 6, 10.0f, config));

    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config, 0.5f);
    CHECK(coasting.should_start_coasting(
        false, 0.0f, false, 0.0f, 6, 10.0f, config));
}

TEST_CASE(coasting_is_blocked_by_driver_intent_braking_grace_slope_and_low_speed)
{
    Config config;
    config.coast_zero_throttle_delay_updates = 1;
    CoastingController coasting;
    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);

    CHECK(!coasting.should_start_coasting(
        true, 0, false, 0.0f, 6, 10.0f, config));
    CHECK(!coasting.should_start_coasting(
        false, 1, false, 0.0f, 6, 10.0f, config));
    CHECK(!coasting.should_start_coasting(
        false, 0, true, 0.0f, 6, 10.0f, config));
    CHECK(!coasting.should_start_coasting(
        false, 0, false, 0.1f, 6, 10.0f, config));
    CHECK(!coasting.should_start_coasting(
        false, 0, false, 0.0f, 6, 4.0f, config));

    config.grade_detection_enabled = true;
    PowertrainContext uphill;
    uphill.grade_percent = 3.0f;
    CHECK(!coasting.should_start_coasting(
        false, 0, false, 0.0f, 6, 10.0f, config, uphill));

    config.in_gear_coasting_enabled = false;
    CHECK(!coasting.should_start_coasting(
        false, 0, false, 0.0f, 6, 10.0f, config));
}


TEST_CASE(coasting_ignores_grade_estimate_when_grade_detection_is_disabled)
{
    Config config;
    config.grade_detection_enabled = false;
    config.coast_zero_throttle_delay_updates = 1;
    CHECK(!config.grade_detection_enabled);

    CoastingController coasting;
    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);
    PowertrainContext apparently_steep_uphill;
    apparently_steep_uphill.grade_percent = 20.0f;

    // Until the acceleration channel has been compared with road pitch in
    // game, an unvalidated estimate must not block normal in-gear coasting.
    CHECK(coasting.should_start_coasting(
        false, 0, false, 0.0f, 6, 10.0f,
        config, apparently_steep_uphill));
}

TEST_CASE(shifter_grade_alone_does_not_hold_upshift_without_high_power_demand)
{
    Config config;
    config.grade_detection_enabled = true;
    config.load_adaptive_shifting_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;

    // A steep road alone is not a reason to delay an economy upshift when the
    // truck is using little throttle and maintaining speed.
    shifter.update_automatic_shifter(
        input, 5, 1201.0f, 15.0f, 0.0f, 0.25f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
}

TEST_CASE(shifter_holds_upshift_on_loaded_uphill_when_speed_is_stable)
{
    Config config;
    config.grade_detection_enabled = true;
    config.load_adaptive_shifting_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;

    shifter.update_automatic_shifter(
        input, 5, 1450.0f, 15.0f, 0.0f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_blocks_upshift_on_loaded_uphill_while_speed_is_falling)
{
    Config config;
    config.grade_detection_enabled = true;
    config.load_adaptive_shifting_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;

    // Even above the stable-speed power-shift ceiling, a loaded uphill truck
    // that is losing speed must not be shifted into a taller ratio.
    shifter.update_automatic_shifter(
        input, 5, 1600.0f, 15.0f, -0.01f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_downshifts_early_when_loaded_uphill_speed_loss_is_sustained)
{
    Config config;
    config.grade_detection_enabled = true;
    config.adaptive_learning_enabled = false;
    config.load_adaptive_shifting_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;

    for (int i = 1; i <= 30; ++i)
    {
        const float speed = 20.0f - 0.025f * static_cast<float>(i);
        shifter.on_speed_sample(
            speed, -0.025f, 0.80f, 0.0f, 6, 1400.0f,
            config, learner, quiet_log, 1.0f, context.rpm_limit, context);
    }

    shifter.update_automatic_shifter(
        input, 6, 1400.0f, 19.25f, -0.025f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::load_downshift);
    CHECK(shifter.requested_gear() < 6);
    const float landing_rpm =
        context.calculate_engine_rpm(shifter.requested_gear(), 19.25f);
    CHECK(landing_rpm >= 1450.0f);
    CHECK(landing_rpm <= context.rpm_limit - 150.0f);
}

TEST_CASE(coasting_refuses_non_finite_speed)
{
    Config config;
    config.coast_zero_throttle_delay_updates = 1;
    CoastingController coasting;
    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);

    CHECK(!coasting.should_start_coasting(
        false, 0, false, 0.0f, 6,
        std::numeric_limits<float>::quiet_NaN(), config));
}

TEST_CASE(coasting_rolling_recovery_requires_ratio_data_and_finite_speed)
{
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    // A speed-only estimate cannot prove a safe landing RPM.
    CHECK_EQ(coasting.calculate_speed_matched_gear(10.0f, 1, 16), 0);
    CHECK_EQ(coasting.calculate_speed_matched_gear(20.0f, 2, 3), 0);

    CHECK_EQ(coasting.calculate_speed_matched_gear(
        std::numeric_limits<float>::quiet_NaN(), 1, 6, context), 0);
    CHECK_EQ(coasting.calculate_speed_matched_gear(
        std::numeric_limits<float>::infinity(), 1, 6, context), 0);
    CHECK_EQ(coasting.calculate_speed_matched_gear(
        -std::numeric_limits<float>::infinity(), 1, 6, context), 0);
}

TEST_CASE(coasting_exact_ratio_recovery_selects_a_safe_landing_rpm)
{
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    const int gear =
        coasting.calculate_speed_matched_gear(15.0f, 1, 6, context);
    CHECK_EQ(gear, 5);

    const float landing_rpm = context.calculate_engine_rpm(gear, 15.0f);
    CHECK(landing_rpm >= 1050.0f);
    CHECK(landing_rpm <= 1700.0f);
}

TEST_CASE(cruise_sailing_starts_as_soon_as_speed_exceeds_target_with_released_pedals)
{
    Config config;
    config.coast_zero_throttle_delay_updates = 60;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();

    // A single fresh zero-throttle sample is enough for cruise sailing; the
    // ordinary in-gear coast debounce must not delay it.
    coasting.on_throttle_sample(0.0f, 0.0f, 12, false, config, 1.0f);
    CHECK(coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 20.25f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 20.24f, 20.0f,
        true, config, context));
    CHECK(coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 22.0f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 22.01f, 20.0f,
        true, config, context));

    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.1f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.1f, 12, 21.0f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, true, 0.0f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        false, 1.0f, false, 0.0f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        true, 0.0f, false, 0.0f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 1, 21.0f, 20.0f,
        true, config, context));

    // Automatic engine-brake and retarder activity must not block sailing.
    context.motor_brake_active = true;
    CHECK(coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));
    context.motor_brake_active = false;
    context.retarder_level = 1;
    CHECK(coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));

    context.retarder_level = 0;
    config.cruise_sailing_enabled = false;
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12, 21.0f, 20.0f,
        true, config, context));
}

TEST_CASE(powertrain_context_requires_complete_contiguous_forward_ratios)
{
    PowertrainContext context = standard_powertrain();
    CHECK(context.has_complete_forward_ratios(6));
    CHECK(!context.has_complete_forward_ratios(7));
    CHECK(!context.has_complete_forward_ratios(0));
    CHECK(!context.has_complete_forward_ratios(33));

    context.forward_ratios[2] = 0.0f;
    CHECK(!context.has_complete_forward_ratios(6));
    context.forward_ratios[2] = 2.2f;
    context.forward_ratios[5] = std::numeric_limits<float>::quiet_NaN();
    CHECK(!context.has_complete_forward_ratios(6));

    context.forward_ratios.clear();
    CHECK(!context.has_complete_forward_ratios(6));
}

TEST_CASE(cruise_sailing_waits_three_seconds_after_each_cruise_speed_decrease)
{
    Config config;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    // The first decrease starts a three-second hold.
    coasting.on_cruise_target_sample(20.0f, 19.0f, 1.0f);
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12,
        19.5f, 19.0f, true, config, context));

    // A second decrease during that window restarts the full hold.
    coasting.on_cruise_target_sample(19.0f, 19.0f, 179.0f);
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12,
        19.5f, 19.0f, true, config, context));
    coasting.on_cruise_target_sample(19.0f, 18.0f, 1.0f);
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12,
        18.5f, 18.0f, true, config, context));

    coasting.on_cruise_target_sample(18.0f, 18.0f, 179.0f);
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12,
        18.5f, 18.0f, true, config, context));
    coasting.on_cruise_target_sample(18.0f, 18.0f, 1.0f);
    CHECK(coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 12,
        18.5f, 18.0f, true, config, context));
}

TEST_CASE(cruise_sailing_start_rejects_speeds_outside_the_valid_hysteresis_window)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    scs_input_event_t event{};

    // The public start method also rejects small sensor noise below +0.25 m/s.
    CHECK(!coasting.start_cruise_sailing(
        input, 12, 20.24f, 1300.0f, 20.0f, config, quiet_log));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);

    CHECK(!coasting.start_cruise_sailing(
        input, 12, 22.01f, 1300.0f, 20.0f, config, quiet_log));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);

    CHECK(!coasting.start_cruise_sailing(
        input, 12, 25.0f, 1300.0f, 20.0f, config, quiet_log));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);

    CHECK(coasting.start_cruise_sailing(
        input, 12, 20.25f, 1300.0f, 20.0f, config, quiet_log));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(brake_automatic_handoff_debounces_and_returns_only_after_throttle)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    scs_input_event_t event{};

    CHECK(config.brake_automatic_handoff_enabled);
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.64f, 0.0f, 8, 20.0f, false, config, 3.0f));
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.80f, 0.03f, 8, 20.0f, false, config, 3.0f));
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 1, 20.0f, false, config, 3.0f));
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 1.99f, false, config, 3.0f));
    CHECK(coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 4.9f, false, config, 3.0f));
    // Sustained heavy braking qualifies even while an EcoDrive downshift is
    // in flight, but the mode toggle waits for a clean command boundary.
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 20.0f, true, config, 2.0f));
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 20.0f, true, config, 1.0f));
    CHECK(!coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 20.0f, true, config, 1.0f));
    CHECK(coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 20.0f, false, config, 0.0f));
    CHECK(coasting.start_brake_automatic_handoff(
        input, 8, config, quiet_log));
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_entry_pending);
    CHECK_EQ(coasting.remembered_gear(), 8);
    CHECK(coasting.is_automatic_gearbox_handoff());

    // Automatic is selected in-place: no Neutral or Drive command is sent.
    coasting.update_brake_automatic_handoff(input, 0.0f, config, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);

    coasting.update_brake_automatic_handoff(input, 0.0f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    // Releasing the brake, rolling to a stop, or waiting indefinitely does
    // not return the gearbox to Sequential.
    for (int i = 0; i < 120; ++i)
        coasting.update_brake_automatic_handoff(
            input, 0.0f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic);
    CHECK(coasting.is_brake_automatic_handoff());

    // Only physical accelerator-pedal demand requests the return toggle.
    coasting.update_brake_automatic_handoff(input, 0.03f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_return_pending);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);

    coasting.update_brake_automatic_handoff(input, 0.03f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::completed);
    CHECK(!coasting.is_brake_automatic_handoff());
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(brake_automatic_handoff_latches_throttle_while_mode_toggle_is_pending)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    scs_input_event_t event{};

    CHECK(coasting.should_start_brake_automatic_handoff(
        0.80f, 0.0f, 8, 20.0f, false, config, 3.0f));
    CHECK(coasting.start_brake_automatic_handoff(
        input, 8, config, quiet_log));

    // Pedal input can arrive before SCS has emitted the first mode key. The
    // controller must finish the pair of toggles in order, not lose the exit.
    coasting.update_brake_automatic_handoff(input, 0.10f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_entry_pending);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);

    coasting.update_brake_automatic_handoff(input, 0.10f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_return_pending);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);

    coasting.update_brake_automatic_handoff(input, 0.10f, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::completed);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(shifter_enters_automatic_handoff_before_custom_brake_downshifting)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    Shifter shifter;
    const PowertrainContext context = standard_powertrain();

    for (int i = 0; i < 3; ++i)
    {
        shifter.on_brake_sample(0.80f, config, 1.0f);
        shifter.update_automatic_shifter(
            input, 6, 1350.0f, 20.0f, -0.5f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 1, 0.0f, true);
    }

    CHECK(coasting.is_brake_automatic_handoff());
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_entry_pending);
    CHECK(!coasting.is_restore_in_progress());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(shifter_enters_automatic_handoff_at_rolling_crawl_before_brake_downshift)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    Shifter shifter;
    const PowertrainContext context = standard_powertrain();

    // Reproduce the failed log boundary: 5th gear, 4.78 m/s, strong brake,
    // released accelerator, and no active plugin shift. The first two
    // debounce updates must hold the gear rather than issue 5->4.
    shifter.on_brake_sample(0.90f, config, 3.0f);
    scs_input_event_t event{};
    for (int i = 0; i < 2; ++i)
    {
        shifter.update_automatic_shifter(
            input, 5, 1028.0f, 4.78f, -2.60f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 1, 0.0f, true);
        CHECK(!coasting.is_brake_automatic_handoff());
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_not_found);
    }

    shifter.update_automatic_shifter(
        input, 5, 1028.0f, 4.78f, -2.60f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 1, 0.0f, true);

    CHECK(coasting.is_brake_automatic_handoff());
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_entry_pending);
    CHECK(!coasting.is_restore_in_progress());

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_brake_automatic_handoff_takes_over_transient_neutral_from_brake_downshift)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    Shifter shifter;
    const PowertrainContext context = standard_powertrain();

    // ATS has reported Neutral during EcoDrive's already-issued 7->6
    // Sequential brake downshift. The gear-down pulse is released and there
    // is no active burst or plugin clutch hold, so Automatic can safely take
    // over using the preserved last forward gear.
    shifter.on_brake_sample(1.0f, config, 60.0f);
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(6);
    shifter.set_shift_purpose(ShiftPurpose::brake_downshift);
    shifter.on_gear_update(
        input, 0, 7, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 6.23f, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);

    scs_input_event_t event{};
    for (int i = 0; i < 2; ++i)
    {
        shifter.update_automatic_shifter(
            input, 0, 943.0f, 6.23f, -0.50f, 0.0f, 1.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 1, 0.0f, true);
        CHECK(!coasting.is_brake_automatic_handoff());
        CHECK(shifter.is_shift_in_progress());
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_not_found);
    }

    shifter.update_automatic_shifter(
        input, 0, 943.0f, 6.23f, -0.50f, 0.0f, 1.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 1, 0.0f, true);

    CHECK(coasting.is_brake_automatic_handoff());
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::brake_automatic_entry_pending);
    CHECK_EQ(coasting.remembered_gear(), 7);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    CHECK(!coasting.is_restore_in_progress());

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(cruise_sailing_neutral_is_pending_until_telemetry_confirms_gear_zero)
{
    Config config;
    InputDevice input;
    CoastingController coasting;

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_entry_pending);
    CHECK(!coasting.is_cruise_sailing());
    CHECK_EQ(coasting.remembered_gear(), 12);
    CHECK_NEAR(coasting.remembered_cruise_speed(), 20.0f, 0.001f);

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK(event.value_bool.value != 0);

    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);
    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());

    // The Neutral key release precedes the immediately queued mode toggle.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(cruise_sailing_waits_for_driver_input_and_honors_safety_exits)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);

    // Crossing the saved set speed is not a request to re-engage.
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 21.2f, 0.0f, 0.0f, false, false, false, context));
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 20.9f, 0.0f, 0.0f, false, false, false, context));
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 20.0f, 0.0f, 0.0f, false, false, false, context));

    // Exceeding the saved cruise target alone must not end free coasting.
    // Low speed remains an automatic safety exit.
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 22.6f, 0.0f, 0.0f, false, false, false, context));
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 30.0f, 0.0f, 0.0f, false, false, false, context));
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 2.0f, 0.0f, 0.0f, false, false, false, context));

    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.2f, 0.0f, false, false, false, context));
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.0f, 0.1f, false, false, false, context));
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.0f, 0.0f, true, false, false, context));
    // A service-brake tap must not end Neutral sailing.
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.0f, 0.0f, false, false, true, context));

    // Automatic engine-brake and retarder activity do not end Neutral sailing.
    PowertrainContext engine_brake_context = context;
    engine_brake_context.motor_brake_active = true;
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.0f, 0.0f, false, false, false, engine_brake_context));
    engine_brake_context.motor_brake_active = false;
    engine_brake_context.retarder_level = 2;
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.0f, 0.0f, false, false, false, engine_brake_context));

    // Direct restore calls must not reintroduce the removed saved-speed exit.
    coasting.start_restore_if_needed(
        input, 0, 20.9f, 0.0f, false, false, false,
        1, 16, config, quiet_log, context);
    CHECK(!coasting.is_restore_in_progress());

    coasting.observe_cruise_state(true);
    CHECK(coasting.cruise_was_active_during_sailing());
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 21.5f, 0.0f, 0.0f, false, false, false, context));
}

TEST_CASE(cruise_sailing_opt_in_safety_exits_are_debounced_and_require_fresh_signals)
{
    Config config;
    config.cruise_sailing_max_overspeed_mps = 5.0f;
    config.cruise_sailing_exit_on_brake = true;
    config.cruise_sailing_exit_on_retarder = true;
    config.cruise_sailing_exit_debounce_updates = 3;
    const PowertrainContext base_context = standard_powertrain();

    const auto enter_sailing = [&](CoastingController& coasting, InputDevice& input)
    {
        CHECK(coasting.start_cruise_sailing(
            input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
        coasting.on_shift_confirmed(
            input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
        CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);
    };

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        const char* reason = nullptr;
        bool safety_exit = false;

        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 24.9f, 0.0f, 0.0f, false, false, false, base_context,
            config, 3.0f, true, true, true, &reason, &safety_exit));
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 25.0f, 0.0f, 0.0f, false, false, false, base_context,
            config, 2.0f, true, true, true, &reason, &safety_exit));
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 24.9f, 0.0f, 0.0f, false, false, false, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 25.0f, 0.0f, 0.0f, false, false, false, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 25.0f, 0.0f, 0.0f, false, false, false, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(coasting.should_restore_from_cruise_sailing(
            0, 25.0f, 0.0f, 0.0f, false, false, false, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(reason && std::string(reason) == "downhill overspeed threshold");
        CHECK(safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        const char* reason = nullptr;
        bool safety_exit = false;

        // A short service-brake tap is discarded when the pedal is released.
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, true, base_context,
            config, 2.0f, true, true, true, &reason, &safety_exit));
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, true, base_context,
            config, 2.0f, true, true, true, &reason, &safety_exit));
        // A telemetry pause preserves the Neutral handoff but not the
        // partially accumulated debounce; fresh braking must start over.
        coasting.reset(true);
        CHECK(coasting.is_cruise_sailing());
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, true, base_context,
            config, 2.0f, true, true, true, &reason, &safety_exit));
        CHECK(coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, true, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(reason && std::string(reason) == "service brake sustained");
        CHECK(safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        PowertrainContext context = base_context;
        context.retarder_level = 2;
        const char* reason = nullptr;
        bool safety_exit = false;

        // Active-but-stale optional telemetry must not be interpreted as live.
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 5.0f, true, false, false, &reason, &safety_exit));
        // A fresh retarder indication accumulates only its own debounce.
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 2.0f, true, true, false, &reason, &safety_exit));
        context.retarder_level = 0;
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 1.0f, true, true, false, &reason, &safety_exit));
        context.retarder_level = 2;
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 2.0f, true, true, false, &reason, &safety_exit));
        CHECK(coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 1.0f, true, true, false, &reason, &safety_exit));
        CHECK(reason && std::string(reason) == "retarder or motor brake sustained");
        CHECK(safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        PowertrainContext context = base_context;
        context.motor_brake_active = true;
        const char* reason = nullptr;
        bool safety_exit = false;

        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 4.0f, true, false, false, &reason, &safety_exit));
        CHECK(coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, false, context,
            config, 3.0f, true, false, true, &reason, &safety_exit));
        CHECK(reason && std::string(reason) == "retarder or motor brake sustained");
        CHECK(safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        const char* reason = nullptr;
        bool safety_exit = true;
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.0f, 0.0f, false, false, true, base_context,
            config, 4.0f, false, true, true, &reason, &safety_exit));
        CHECK(!safety_exit);
        CHECK(coasting.should_restore_from_cruise_sailing(
            0, 21.0f, 0.03f, 0.0f, false, false, false, base_context,
            config, 1.0f, true, true, true, &reason, &safety_exit));
        CHECK(reason && std::string(reason) == "driver pedal request");
        CHECK(!safety_exit);
    }
}

TEST_CASE(cruise_sailing_speed_limit_exit_requires_fresh_limit_rising_speed_and_safe_restore)
{
    Config config;
    config.speed_limit_awareness_enabled = true;
    config.cruise_sailing_speed_limit_margin_mps = 2.0f;
    config.cruise_sailing_exit_debounce_updates = 4;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.speed_limit_mps = 20.0f;

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);

    const char* reason = nullptr;
    bool safety_exit = false;

    // Exactly at the configured margin is not an exceedance.
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 3.0f, true, false, false, &reason, &safety_exit,
        true, 0.10f));
    CHECK(!safety_exit);

    // A flat or falling speed does not qualify as downhill speed growth.
    context.speed_limit_mps = 19.0f;
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 3.0f, true, false, false, &reason, &safety_exit,
        true, 0.0f));
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 3.0f, true, false, false, &reason, &safety_exit,
        true, -0.02f));

    // A positive speed trend at a freshly updated lower speed limit starts
    // the debounce; it must remain true for the full elapsed duration.
    context.retarder_level = 2;
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 2.0f, true, true, false, &reason, &safety_exit,
        true, 0.10f));
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 1.0f, true, true, false, &reason, &safety_exit,
        true, 0.10f));
    CHECK(reason == nullptr);
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 1.0f, true, true, false, &reason, &safety_exit,
        true, 0.10f));
    CHECK(reason && std::string(reason) ==
        "fresh speed limit exceeded while speed is rising");
    CHECK(safety_exit);

    // The trigger uses the existing ratio/RPM-safe restore selector and
    // deliberately does not request automatic cruise resume.
    coasting.start_restore_if_needed(
        input, 0, 22.0f, 0.0f, false, false, false,
        1, 16, config, quiet_log, context, true, false, reason);
    CHECK(coasting.is_restore_in_progress());
    const int target = coasting.restore_target_gear();
    CHECK(target >= 1);
    CHECK(context.has_ratio_for_gear(target));
    CHECK(context.calculate_engine_rpm(target, 22.0f) <= 1700.0f);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, 22.0f, config, quiet_log);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // A telemetry pause preserves the Neutral handoff but must restart the
    // speed-limit debounce so stale elapsed time cannot accumulate.
    InputDevice paused_input;
    CoastingController paused_coasting;
    CHECK(paused_coasting.start_cruise_sailing(
        paused_input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    paused_coasting.on_shift_confirmed(
        paused_input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    CHECK(!paused_coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 3.0f, true, false, false, &reason, &safety_exit,
        true, 0.10f));
    paused_coasting.reset(true);
    CHECK(paused_coasting.is_cruise_sailing());
    CHECK(!paused_coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 3.0f, true, false, false, &reason, &safety_exit,
        true, 0.10f));
    CHECK(paused_coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.0f, false, false, false, context,
        config, 1.0f, true, false, false, &reason, &safety_exit,
        true, 0.10f));
}

TEST_CASE(cruise_sailing_speed_limit_exit_ignores_disabled_or_stale_limit_data)
{
    Config config;
    config.cruise_sailing_speed_limit_margin_mps = 5.0f;
    config.cruise_sailing_exit_debounce_updates = 1;
    PowertrainContext context = standard_powertrain();
    context.speed_limit_mps = 20.0f;

    const auto enter_sailing = [&](CoastingController& coasting, InputDevice& input)
    {
        CHECK(coasting.start_cruise_sailing(
            input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
        coasting.on_shift_confirmed(
            input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    };

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        const char* reason = nullptr;
        bool safety_exit = true;
        // The channel may still have a cached value, but stale/unavailable
        // samples never authorize a speed-limit safety exit.
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 30.0f, 0.0f, 0.0f, false, false, false, context,
            config, 10.0f, true, false, false, &reason, &safety_exit,
            false, 0.10f));
        CHECK(!safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        PowertrainContext no_limit = context;
        no_limit.speed_limit_mps = 0.0f;
        const char* reason = nullptr;
        bool safety_exit = true;
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 30.0f, 0.0f, 0.0f, false, false, false, no_limit,
            config, 10.0f, true, false, false, &reason, &safety_exit,
            true, 0.10f));
        CHECK(!safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        Config disabled = config;
        disabled.speed_limit_awareness_enabled = false;
        const char* reason = nullptr;
        bool safety_exit = true;
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 30.0f, 0.0f, 0.0f, false, false, false, context,
            disabled, 10.0f, true, false, false, &reason, &safety_exit,
            true, 0.10f));
        CHECK(!safety_exit);
    }

    {
        InputDevice input;
        CoastingController coasting;
        enter_sailing(coasting, input);
        const char* reason = nullptr;
        bool safety_exit = false;
        CHECK(!coasting.should_restore_from_cruise_sailing(
            0, 30.0f, 0.0f, 0.0f, false, false, false, context,
            config, 10.0f, true, false, false, &reason, &safety_exit,
            true, -0.10f));
        CHECK(!safety_exit);
    }
}

TEST_CASE(cruise_sailing_reengages_when_cruise_requests_torque_without_pedal_input)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    coasting.observe_cruise_state(true);

    // The raw pedal channel remains zero, while effective throttle becomes
    // positive because cruise control is requesting engine torque.
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 22.0f, 0.0f, 0.25f, false, true, false, context));

    coasting.start_restore_if_needed(
        input, 0, 22.0f, 0.0f, true, false, false,
        1, 16, config, quiet_log, context, true, false);

    CHECK_EQ(coasting.sailing_phase(), SailingPhase::automatic_selection_pending);
    CHECK(coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    const int target = coasting.restore_target_gear();
    CHECK(target > 1);
    CHECK(context.calculate_engine_rpm(target, 22.0f) <= 1700.0f);
    CHECK(context.calculate_engine_rpm(target, 20.0f) <= 1700.0f);

    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, 22.0f, config, quiet_log);

    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK(coasting.is_post_neutral_recovery());

    // Cruise is still active, so re-engagement must not issue another
    // cruise-resume button press.
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(cruise_sailing_reuses_only_the_measured_gear_when_ratios_are_unavailable)
{
    Config config;
    InputDevice input;
    CoastingController coasting;

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    CHECK_EQ(coasting.calculate_speed_matched_gear(
        20.0f, 1, 16, PowertrainContext{}), 12);
    CHECK_EQ(coasting.calculate_speed_matched_gear(
        30.0f, 1, 16, PowertrainContext{}), 0);

    CoastingController without_snapshot;
    CHECK_EQ(without_snapshot.calculate_speed_matched_gear(
        20.0f, 1, 16, PowertrainContext{}), 0);
}


TEST_CASE(coasting_automatic_handoff_diagnostics_are_rate_limited_and_distinguish_queued_from_emitted_inputs)
{
    Config config;
    config.shift_logging = true;
    InputDevice input;
    CoastingController coasting;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger));

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(input.is_gearbox_mode_toggle_pending());

    for (int i = 0; i < 299; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 22.0f, 1.0f, config, logger);

    CHECK(std::none_of(
        messages.begin(), messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        }));

    coasting.update_automatic_handoff_diagnostics(
        input, 0, 22.0f, 1.0f, config, logger);
    auto status = std::find_if(
        messages.begin(), messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(status != messages.end());
    if (status != messages.end())
        CHECK(status->find("phase=waiting_transemi") != std::string::npos);
    if (status != messages.end())
        CHECK(status->find("transemi=queued") != std::string::npos);
    if (status != messages.end())
        CHECK(status->find("geardrive=not requested") != std::string::npos);
    if (status != messages.end())
        CHECK(status->find("mode readback") != std::string::npos);

    // Once the mode key is actually emitted, the next report must say so.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.update_automatic_gearbox_mode(input, config, logger);

    const std::size_t before_emitted_status = messages.size();
    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 22.0f, 1.0f, config, logger);
    CHECK(messages.size() > before_emitted_status);
    status = std::find_if(
        messages.begin() + static_cast<std::ptrdiff_t>(before_emitted_status),
        messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(status != messages.end());
    if (status != messages.end())
        CHECK(status->find("phase=waiting_safe_gear") != std::string::npos);
    if (status != messages.end())
        CHECK(status->find("transemi=emitted") != std::string::npos);
}

TEST_CASE(coasting_automatic_handoff_diagnostics_report_drive_stage_and_rejection_reason)
{
    Config config;
    config.shift_logging = true;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1500.0f;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger));
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    // Gear 5 is above the rolling floor at this speed, but its predicted
    // landing RPM is higher than this truck's configured safe range.
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 5, 6, 18.14f, context, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());

    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 18.14f, 1.0f, config, logger);

    const auto rpm_status = std::find_if(
        messages.begin(), messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(rpm_status != messages.end());
    if (rpm_status != messages.end())
        CHECK(rpm_status->find("last rejected=5 (predicted RPM out of range)") != std::string::npos);
    CHECK(!input.is_clutch_held());

    // A gear below the rolling minimum reports that separate rejection cause.
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 3, 6, 18.14f, context, config, logger));
    const std::size_t before_floor_status = messages.size();
    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 18.14f, 1.0f, config, logger);
    const auto floor_status = std::find_if(
        messages.begin() + static_cast<std::ptrdiff_t>(before_floor_status),
        messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(floor_status != messages.end());
    if (floor_status != messages.end())
        CHECK(floor_status->find("last rejected=3 (below rolling floor)") != std::string::npos);

    // A separate restore request requires a distinct, emitted geardrive key.
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.20f, false, true, false,
        1, 6, config, logger, context);
    CHECK(coasting.is_restore_in_progress());

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, 0, true, 6, config, logger,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 1.0f);
    CHECK(input.is_gear_drive_pending());

    // Next rate-limited status should identify the separate Drive stage.
    const std::size_t before_drive_status = messages.size();
    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 18.14f, 1.0f, config, logger);
    auto drive_status = std::find_if(
        messages.begin() + static_cast<std::ptrdiff_t>(before_drive_status),
        messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(drive_status != messages.end());
    if (drive_status != messages.end())
        CHECK(drive_status->find("phase=waiting_geardrive") != std::string::npos);
    if (drive_status != messages.end())
        CHECK(drive_status->find("geardrive=queued") != std::string::npos);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.update_restore_logic(
        input, 0, true, 6, config, logger,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 1.0f);

    const std::size_t before_emitted_drive_status = messages.size();
    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 18.14f, 1.0f, config, logger);
    drive_status = std::find_if(
        messages.begin() + static_cast<std::ptrdiff_t>(before_emitted_drive_status),
        messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(drive_status != messages.end());
    if (drive_status != messages.end())
        CHECK(drive_status->find("phase=waiting_safe_gear") != std::string::npos);
    if (drive_status != messages.end())
        CHECK(drive_status->find("geardrive=emitted") != std::string::npos);

    // Diagnostic time never triggers a mode toggle, gear pulse or clutch hold.
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_automatic_handoff_diagnostics_report_blocked_toggle_and_retry_after_reactivation)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    Config config;
    config.shift_logging = true;
    CoastingController coasting;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger));
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // Inactivity before the mode key is queued must not be mistaken for an
    // emitted toggle. The controller simply retries when SCS reactivates.
    host.set_active(false);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_gearbox_mode_toggle_pending());
    coasting.update_automatic_gearbox_mode(input, config, logger);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);

    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 22.0f, 1.0f, config, logger);
    auto blocked_status = std::find_if(
        messages.begin(), messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(blocked_status != messages.end());
    CHECK(blocked_status->find("transemi=not queued") != std::string::npos);
    CHECK(coasting.is_automatic_gearbox_handoff());

    host.set_active(true);
    coasting.update_automatic_gearbox_mode(input, config, logger);
    CHECK(input.is_gearbox_mode_toggle_pending());

    const std::size_t before_retry_status = messages.size();
    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_handoff_diagnostics(
            input, 0, 22.0f, 1.0f, config, logger);
    const auto retry_status = std::find_if(
        messages.begin() + static_cast<std::ptrdiff_t>(before_retry_status),
        messages.end(),
        [](const std::string& message)
        {
            return message.find("Automatic handoff still waiting") != std::string::npos;
        });
    CHECK(retry_status != messages.end());
    CHECK(retry_status->find("transemi=queued") != std::string::npos);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(coasting_automatic_neutral_handoff_accepts_only_a_safe_game_selected_gear)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1500.0f;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger));

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 0);

    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());

    // Do not accept a gear until SCS has actually emitted the Automatic
    // toggle, even if a forward gear arrives immediately afterwards.
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, context, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    // A safe game-selected cruising gear can end the handoff even if it is
    // selected before the saved-speed restore threshold is reached.
    CHECK(!coasting.is_restore_in_progress());

    // Gear 2 is ratio-backed but its predicted landing RPM exceeds the safe
    // ceiling. The controller stays in Automatic and does not apply clutch.
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 2, 6, 18.14f, context, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());
    CHECK(std::any_of(messages.begin(), messages.end(),
        [](const std::string& value)
        {
            return value.find("Automatic gearbox gear 2 rejected") != std::string::npos;
        }));

    // Sixth is safe at the same road speed, so accept it and queue the return
    // to Sequential.
    CHECK(coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, context, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(coasting.remembered_gear(), 6);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    coasting.update_automatic_gearbox_mode(input, config, logger);
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(coasting_early_automatic_gear_selection_preserves_or_cancels_cruise_resume)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // ETS2 can return to Drive before the saved-speed threshold. This must
    // still resume the saved cruise target after Sequential is restored.
    CHECK(coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, context, config, quiet_log));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    coasting.update_automatic_gearbox_mode(input, config, quiet_log);
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK_EQ(event.value_bool.value, 0);

    InputDevice cancelled_input;
    CoastingController cancelled;
    CHECK(cancelled.start_cruise_sailing(
        cancelled_input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    cancelled.on_shift_confirmed(
        cancelled_input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    cancelled.observe_cruise_state(true);
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK(cancelled.accept_automatic_gear_selection(
        cancelled_input, 6, 6, 18.14f, context, config, quiet_log));
    CHECK(cancelled.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    cancelled.update_automatic_gearbox_mode(cancelled_input, config, quiet_log);
    CHECK(!cancelled.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(cancelled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_automatic_handoff_accepts_dynamic_safe_gear_after_drive_is_emitted)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 0);

    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);
    CHECK(coasting.is_automatic_gearbox_handoff());

    // Automatic mode is entered on Neutral confirmation, not on recovery.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    // Explicit pedal demand, not merely reaching the saved cruise speed,
    // starts the Automatic recovery.
    coasting.start_restore_if_needed(
        input, 0, 22.0f, 0.20f, false, true, false,
        1, 6, config, logger, context,
        true, true, "driver pedal request");
    CHECK(coasting.is_restore_in_progress());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(coasting.restore_target_gear(), 6);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    // Before geardrive is actually emitted, a forward gear readback cannot
    // complete the handoff (it could be stale or pre-existing telemetry).
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 4, 6, 13.9f, context, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(coasting.is_restore_in_progress());

    coasting.update_restore_logic(
        input, 0, true, 6, config, logger,
        shift_in_progress, requested_gear, purpose, shift_wait_updates,
        1.0f);

    // Drive is a separate SCS mix from transemi. Wait for Drive to be emitted.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 0);

    // Even after many minutes of simulated update time in Neutral, stay in
    // Automatic. There is no timer-driven return toggle, clutch hold or
    // sequential gear-up fallback.
    for (int attempt = 0; attempt < 5; ++attempt)
    {
        // This is the per-frame call order used by telemetry. Once the wait
        // message is logged, the mode updater must not re-arm it every frame.
        coasting.update_automatic_gearbox_mode(input, config, logger);
        coasting.update_restore_logic(
            input, 0, true, 6, config, logger,
            shift_in_progress, requested_gear, purpose, shift_wait_updates,
            3600.0f);
        CHECK(coasting.is_automatic_gearbox_handoff());
        CHECK(coasting.is_restore_in_progress());
        CHECK(!input.is_clutch_held());
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_not_found);
    }

    // Remaining in Automatic is expected, but the same wait state is logged
    // only once; five-second handoff summaries provide the continuing status.
    CHECK_EQ(
        std::count_if(
            messages.begin(), messages.end(),
            [](const std::string& message)
            {
                return message.find("waiting in Automatic for ETS2") != std::string::npos;
            }),
        1);

    // Gear 3 is below the current rolling minimum at 13.9 m/s and cannot
    // complete recovery even though the game has entered Drive.
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 3, 6, 13.9f, context, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The original restore target was gear 6 at 22 m/s. After the truck slows,
    // gear 4 is now a valid ratio-backed selection in the current safe RPM
    // band and above the rolling minimum, so it must be accepted.
    const float selected_rpm = context.calculate_engine_rpm(4, 13.9f);
    CHECK(selected_rpm >= 500.0f && selected_rpm <= 1700.0f);
    CHECK(coasting.accept_automatic_gear_selection(
        input, 4, 6, 13.9f, context, config, logger));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);

    coasting.update_automatic_gearbox_mode(input, config, logger);
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    // Cruise must resume after the pedal-triggered recovery returns to
    // Sequential, and the just-resumed target must not immediately re-enter
    // Neutral while the speed settles.
    CHECK(!coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 4,
        14.4f, 14.0f, true, config, context));
    coasting.on_cruise_target_sample(0.0f, 14.0f, 180.0f);
    CHECK(coasting.should_start_cruise_sailing(
        false, 0.0f, false, 0.0f, 0.0f, 4,
        14.4f, 14.0f, true, config, context));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK_EQ(event.value_bool.value, 0);
}


TEST_CASE(automatic_handoff_reset_after_safe_gear_keeps_sequential_return_and_cruise_resume)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log));
    // Neutral key down/up.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);

    // The hard overspeed safety exit may restore and resume the saved
    // cruise target without a pedal request.
    coasting.start_restore_if_needed(
        input, 0, 24.50f, 0.0f, false, false, false,
        1, 6, config, quiet_log, context, true, true);
    CHECK(coasting.is_automatic_gearbox_handoff());

    // Automatic key down/up.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // Saved cruise speed makes this a restore that must resume cruise.
    // Deliver the protected restore's separate Drive command before accepting
    // the selected forward gear.
    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 1.0f);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK(event.value_bool.value == 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(coasting.accept_automatic_gear_selection(
        input, 6, 6, 24.50f, context, config, quiet_log));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!coasting.is_restore_in_progress());

    // Model a telemetry-only pause while the semantic input device stays
    // active. Its pending return toggle and handoff intentionally survive;
    // a real input-device inactive callback now cancels them.
    input.cancel_pending_commands();
    coasting.reset();
    CHECK(coasting.is_automatic_gearbox_handoff());

    // The pending return keypress is delivered, then the controller queues
    // cruise resume only after the mode toggle has actually been sent.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);
    coasting.update_automatic_gearbox_mode(input, config, quiet_log);
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    // Cruise resume is intentionally delayed by the input device.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(cruise_sailing_restores_a_speed_safe_gear_on_pedal_without_resuming_cruise)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);

    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 20.9f, 0.2f, 0.0f, true, false, false, context));
    coasting.start_restore_if_needed(
        input, 0, 20.9f, 0.2f, false, true, false,
        1, 16, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    const int target = coasting.restore_target_gear();
    CHECK(target >= 1);
    CHECK(target != 1);

    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, 20.9f, config, quiet_log);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());

    // A pedal request restores the drivetrain but does not silently re-enable cruise.
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(cruise_sailing_does_not_resume_cruise_if_it_is_still_active)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    coasting.start_restore_if_needed(
        input, 0, 20.9f, 0.0f, true, true, false,
        1, 16, config, quiet_log, context);
    const int target = coasting.restore_target_gear();
    CHECK(target >= 1);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, 20.9f, config, quiet_log);

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(cruise_sailing_cancellation_near_saved_target_does_not_reenable_cruise)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);

    // The game previously had cruise active; the player switches it off while
    // EcoDrive is sailing in neutral, at a speed still near the saved target.
    coasting.observe_cruise_state(true);
    CHECK(coasting.cruise_was_active_during_sailing());
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 20.9f, 0.0f, 0.0f, false, false, false, context));

    constexpr float current_speed = 20.9f;
    const bool cruise_active = false;
    const bool cruise_cancel_exit =
        coasting.cruise_was_active_during_sailing() && !cruise_active;
    const bool resume_cruise = false;
    const bool force_restore = cruise_cancel_exit;
    CHECK(cruise_cancel_exit);
    CHECK(!resume_cruise);
    CHECK(force_restore);

    // Mirror telemetry orchestration: a cancellation is a forced restore but
    // the explicit resume decision must remain false even near the saved set
    // speed.
    coasting.start_restore_if_needed(
        input, 0, current_speed, 0.0f, cruise_active, false, false,
        1, 16, config, quiet_log, context,
        force_restore, resume_cruise);
    CHECK(coasting.is_restore_in_progress());

    const int target = coasting.restore_target_gear();
    CHECK(target >= 1);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, current_speed, config, quiet_log);

    // The restore is complete, but no cruise-resume command was queued.
    CHECK(input.request_command(InputDevice::Command::gear_up));
    input.cancel_gear_command();
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(cruise_sailing_forced_safety_restore_resumes_cruise_only_when_authorized)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);

    // Explicit authorization is retained for a forced safety exit that should
    // restore cruise after a safe gear has been confirmed.
    coasting.start_restore_if_needed(
        input, 0, 20.9f, 0.0f, false, false, false,
        1, 16, config, quiet_log, context,
        true, true);
    CHECK(coasting.is_restore_in_progress());

    const int target = coasting.restore_target_gear();
    CHECK(target >= 1);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, 20.9f, config, quiet_log);

    // Cruise resume is queued only because the caller explicitly authorized it.
    CHECK(!input.request_command(InputDevice::Command::gear_up));
}

TEST_CASE(cruise_sailing_neutralize_timeout_cancels_the_queued_input)
{
    Config config;
    InputDevice input;
    CoastingController coasting;

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_neutralize_failed(input);
    CHECK(!coasting.is_cruise_sailing());
    CHECK_EQ(coasting.remembered_cruise_speed(), 0.0f);

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
}

TEST_CASE(coasting_keeps_manual_neutral_without_a_drive_request)
{
    Config config;
    CoastingController coasting;
    InputDevice input;

    CHECK(!coasting.should_restore_from_neutral(
        0, 0.0f, false, false, config));

    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, false, false, false,
        1, 6, config, quiet_log, standard_powertrain());

    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 0);
    CHECK(!input.is_clutch_held());
}

TEST_CASE(coasting_preserves_intentional_manual_neutral_without_drive_request)
{
    Config config;
    CoastingController coasting;
    InputDevice input;

    // Neutral without an explicit request remains the driver's choice.
    CHECK(!coasting.should_restore_from_neutral(
        0, 0.0f, false, false, config));
    CHECK(!coasting.should_restore_from_neutral(
        0, config.restore_throttle - 0.01f, false, false, config));
    CHECK(!coasting.should_restore_from_neutral(
        0, std::numeric_limits<float>::quiet_NaN(), false, false, config));

    // Do not change gear, hold clutch, or queue input while the player
    // remains in neutral without throttle or active cruise.
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, false, false, false,
        1, 6, config, quiet_log, standard_powertrain());

    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 0);
    CHECK(!input.is_clutch_held());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_neutral_recovery_only_applies_in_neutral_and_when_idle)
{
    Config config;
    CoastingController coasting;

    // Any selected gear other than neutral must bypass neutral recovery.
    CHECK(!coasting.should_restore_from_neutral(
        1, 1.0f, true, true, config));
    CHECK(!coasting.should_restore_from_neutral(
        6, 1.0f, true, true, config));
    CHECK(!coasting.should_restore_from_neutral(
        -1, 1.0f, true, true, config));

    // Do not start a second recovery while one is already in progress.
    coasting.set_restore_in_progress(true);
    CHECK(!coasting.should_restore_from_neutral(
        0, 1.0f, true, true, config));
}

TEST_CASE(coasting_rolling_neutral_drive_request_defers_without_safe_ratios)
{
    Config config;
    CoastingController coasting;
    InputDevice input;

    CHECK(coasting.should_restore_from_neutral(
        0, 0.25f, false, false, config));

    // The request is recognized, but no guessed moving gear is engaged when
    // the transmission ratios needed to prove safe landing RPM are missing.
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.25f, false, true, false,
        1, 6, config, quiet_log, PowertrainContext{});

    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 0);
    CHECK(!input.is_clutch_held());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_recovers_external_neutral_on_rolling_driver_throttle)
{
    Config config;
    CoastingController coasting;
    InputDevice input;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_gear(6);

    CHECK(coasting.should_restore_from_neutral(
        0, 0.25f, false, false, config));

    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.25f, false, true, false,
        1, 6, config, quiet_log, context);

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 6);
    CHECK(input.is_clutch_held());
}

TEST_CASE(coasting_recovers_external_neutral_on_rolling_active_cruise)
{
    Config config;
    CoastingController coasting;
    InputDevice input;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.should_restore_from_neutral(
        0, 0.0f, true, true, config));

    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 6);
    CHECK(input.is_clutch_held());
}

TEST_CASE(coasting_cruise_recovery_uses_speed_matched_gear_when_moving)
{
    Config config;
    config.takeoff_gear = 1;
    CoastingController coasting;
    InputDevice input;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_gear(6);
    coasting.set_remembered_cruise_speed(22.0f);

    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 6);
    const float landing_rpm = context.calculate_engine_rpm(
        coasting.restore_target_gear(), 18.14f);
    CHECK(landing_rpm >= 500.0f);
    CHECK(landing_rpm <= 1700.0f);
    CHECK(landing_rpm <= context.rpm_limit - 150.0f);
}

TEST_CASE(coasting_cruise_recovery_uses_takeoff_gear_at_very_low_speed)
{
    Config config;
    config.takeoff_gear = 2;
    CoastingController coasting;
    InputDevice input;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_cruise_speed(22.0f);

    coasting.start_restore_if_needed(
        input, 0, 2.0f, 0.2f, true, true, false,
        1, 6, config, quiet_log, context);

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 2);
}

TEST_CASE(coasting_rolling_recovery_defers_without_transmission_ratios)
{
    Config config;
    CoastingController coasting;
    InputDevice input;
    coasting.set_remembered_cruise_speed(22.0f);

    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, PowertrainContext{});

    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 0);
    CHECK(!input.is_clutch_held());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_rolling_recovery_defers_invalid_speed_without_queueing_inputs)
{
    const float invalid_speeds[] = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity()
    };

    for (const float speed : invalid_speeds)
    {
        Config config;
        CoastingController coasting;
        InputDevice input;
        coasting.set_remembered_cruise_speed(22.0f);

        coasting.start_restore_if_needed(
            input, 0, speed, 0.2f, true, true, false,
            1, 6, config, quiet_log, standard_powertrain());

        CHECK(!coasting.is_restore_in_progress());
        CHECK_EQ(coasting.restore_target_gear(), 0);
        CHECK(!input.is_clutch_held());

        scs_input_event_t event{};
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_not_found);
    }
}

TEST_CASE(coasting_very_low_speed_recovery_allows_takeoff_without_ratios)
{
    Config config;
    config.takeoff_gear = 2;
    CoastingController coasting;
    InputDevice input;
    coasting.set_remembered_cruise_speed(22.0f);

    coasting.start_restore_if_needed(
        input, 0, 2.0f, 0.2f, true, true, false,
        1, 6, config, quiet_log, PowertrainContext{});

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 2);
    CHECK(input.is_clutch_held());
}


TEST_CASE(coasting_restore_keeps_clutch_hold_if_restore_target_temporarily_exceeds_gear_count)
{
    Config config;
    CoastingController coasting;
    InputDevice input;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    coasting.observe_effective_clutch(1.0f, 1);
    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;

    // A temporary drop in available gear metadata must neither release the
    // clutch nor discard the saved restore target.
    coasting.update_restore_logic(
        input, 0, true, 5, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    CHECK_EQ(coasting.restore_target_gear(), 6);
    CHECK(!shift_in_progress);

    // Once the reported gear range is valid again, the still-fresh post-hold
    // readback can authorize the first gear-up pulse.
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);
    CHECK(input.is_clutch_held());
}

TEST_CASE(coasting_restore_requires_fresh_disengaged_clutch_readback_before_every_pulse)
{
    Config config;
    config.restore_wait_updates = 2;
    CoastingController coasting;
    InputDevice input;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    scs_input_event_t event{};

    // The requested clutch hold itself must be delivered, but does not prove
    // that the game has actually disengaged the clutch.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);

    // Missing readback, an old sequence, and a released/partially engaged
    // clutch must all prevent the gear-up command.
    for (int i = 0; i < 10; ++i)
        coasting.update_restore_logic(
            input, 0, true, 6, config, quiet_log,
            shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(!shift_in_progress);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

    coasting.observe_effective_clutch(0.5f, 1);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(!shift_in_progress);

    coasting.observe_effective_clutch(1.0f, 2);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);
    CHECK_EQ(purpose, ShiftPurpose::restore);
    CHECK(input.is_clutch_held());

    // The first step has to reach the input callback before the test may
    // simulate the game's gear acknowledgement.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    // The previous sample cannot authorize another pulse after an
    // acknowledgement. Only the next sample can.
    shift_in_progress = false;
    requested_gear = 0;
    purpose = ShiftPurpose::none;
    coasting.on_shift_confirmed(
        input, ShiftPurpose::restore, 1, 6, config, quiet_log);
    coasting.update_restore_logic(
        input, 1, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(!shift_in_progress);
    CHECK(input.is_clutch_held());
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

    coasting.observe_effective_clutch(1.0f, 3);
    coasting.update_restore_logic(
        input, 1, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 2);
    CHECK(input.is_clutch_held());
}

TEST_CASE(coasting_restore_uses_clutch_and_acknowledged_single_gear_steps)
{
    Config config;
    config.restore_wait_updates = 2;
    CoastingController coasting;
    InputDevice input;
    Shifter shifter;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_cruise_speed(22.0f);

    // A readback from before the hold request cannot authorize restoration.
    coasting.observe_effective_clutch(1.0f, 1);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 6);
    CHECK(input.is_clutch_held());

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    scs_input_event_t event{};

    // Consume the requested clutch press. No gear command may follow until
    // a sample newer than the pre-hold sample reports full disengagement.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);

    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(!shift_in_progress);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

    std::uint64_t clutch_sequence = 1;
    coasting.observe_effective_clutch(0.5f, ++clutch_sequence);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(!shift_in_progress);
    coasting.observe_effective_clutch(1.0f, ++clutch_sequence);

    // Begin with one gear-up step from neutral to first.
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);

    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);
    CHECK_EQ(purpose, ShiftPurpose::restore);

    // The clutch press was already delivered before waiting for readback.
    // Once confirmed, exactly one gear-up press and release is emitted.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(input.is_clutch_held());

    // Do not advance to second until telemetry confirms first.
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);
    shifter.on_gear_update(
        input, 1, 0, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(input.is_clutch_held());

    // Start the sequential restore delay after each acknowledged gear.
    for (int next_gear = 2; next_gear <= 6; ++next_gear)
    {
        coasting.observe_effective_clutch(1.0f, ++clutch_sequence);
        shift_in_progress = shifter.is_shift_in_progress();
        requested_gear = shifter.requested_gear();
        purpose = shifter.shift_purpose();
        shift_wait_updates = shifter.shift_wait_updates();
        shifter.on_rpm_tick(25.0f);

        coasting.update_restore_logic(
            input, next_gear - 1, true, 6, config, quiet_log,
            shift_in_progress, requested_gear, purpose, shift_wait_updates, 1.0f);
        CHECK(!shift_in_progress);
        CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

        coasting.update_restore_logic(
            input, next_gear - 1, true, 6, config, quiet_log,
            shift_in_progress, requested_gear, purpose, shift_wait_updates, 1.0f);
        CHECK(shift_in_progress);
        CHECK_EQ(requested_gear, next_gear);
        CHECK_EQ(purpose, ShiftPurpose::restore);
        CHECK(input.is_clutch_held());

        // Exactly one gear-up press and release for each acknowledged step.
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 1);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);

        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(next_gear);
        shifter.set_shift_purpose(ShiftPurpose::restore);
        shifter.on_gear_update(
            input, next_gear, next_gear - 1, 6,
            config, coasting, learner, tracker, quiet_log);

        if (next_gear < 6)
        {
            CHECK(input.is_clutch_held());
            CHECK(coasting.is_restore_in_progress());

            // A normal gear command is still accepted: cruise resume has not
            // been queued before the speed-safe restoration target is reached.
            CHECK(input.request_command(InputDevice::Command::gear_up));
            input.cancel_gear_command();
        }
    }

    // Final gear acknowledgement still does not release the clutch. Require
    // a new simulation sample after that acknowledgement.
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    coasting.observe_effective_clutch(1.0f, ++clutch_sequence);
    shift_in_progress = shifter.is_shift_in_progress();
    requested_gear = shifter.requested_gear();
    purpose = shifter.shift_purpose();
    shift_wait_updates = shifter.shift_wait_updates();
    coasting.update_restore_logic(
        input, 6, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);

    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.restore_target_gear(), 0);
    // Cruise is already reported active in this test, so do not toggle it
    // again. Normal gear input remains available after restoration completes.
    CHECK(input.request_command(InputDevice::Command::gear_up));
    input.cancel_gear_command();

    // The next input callback releases the held clutch only after target gear
    // telemetry has confirmed the safe engagement gear.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(shifter_accepts_game_selected_neutral_restore_target_and_waits_for_fresh_clutch_sample)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    // Model cruise sailing ending while the game is already rolling. The
    // calculated restore target is deliberately above first gear.
    coasting.set_remembered_cruise_speed(22.0f);
    // This test exercises protected restoration after a caller has
    // explicitly requested it; the saved speed alone is not the trigger.
    coasting.start_restore_if_needed(
        input, 0, 21.5f, 0.0f, false, false, false,
        1, 6, config, quiet_log, context, true, true);
    CHECK(coasting.is_restore_in_progress());
    const int target = coasting.restore_target_gear();
    CHECK(target > 1);

    // A fresh effective-clutch sample authorizes the initial sequential pulse.
    coasting.observe_effective_clutch(1.0f, 1);
    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, 0, false, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates,
        static_cast<float>(config.restore_wait_updates) + 1.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);
    CHECK_EQ(purpose, ShiftPurpose::restore);

    // Deliver the clutch hold and gear-up pulse as SCS would receive them.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    // In the ecodrive4 run, ETS2 reported the already-calculated target gear
    // (e.g. 12) rather than the intermediate gear 1 requested by the plugin.
    // That is a successful game-selected target, not a manual override.
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);
    shifter.on_gear_update(
        input, target, 0, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 21.5f, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    CHECK_EQ(coasting.restore_target_gear(), target);
    CHECK_NEAR(coasting.remembered_cruise_speed(), 22.0f, 0.001f);
    CHECK_EQ(tracker.metrics().restore_shifts, 1u);

    // The sample which preceded the game-selected gear readback cannot
    // release the clutch. A new effective-clutch sample is still required.
    shift_in_progress = false;
    requested_gear = 0;
    purpose = ShiftPurpose::none;
    coasting.update_restore_logic(
        input, target, false, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 10.0f);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    coasting.observe_effective_clutch(1.0f, 2);
    coasting.update_restore_logic(
        input, target, false, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 10.0f);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK(coasting.is_post_neutral_recovery());

    // Saved cruise restoration is queued only after the final clutch
    // confirmation; normal gear commands remain blocked behind that action.
    CHECK(!input.request_command(InputDevice::Command::gear_up));
}

TEST_CASE(shifter_accepts_game_selected_target_after_restore_pulse_timeout)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, false, false, false,
        1, 6, config, quiet_log, context, true, true);
    CHECK(coasting.is_restore_in_progress());
    CHECK(!coasting.is_automatic_gearbox_handoff());
    const int target = coasting.restore_target_gear();
    CHECK(target > 1);

    coasting.observe_effective_clutch(1.0f, 1);
    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);

    // Consume clutch and gear-up pulse, then let the first restore command time
    // out while ETS2 is still reporting Neutral.
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);
    for (int i = 0; i < 120; ++i)
        shifter.on_gear_update(
            input, 0, 0, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(coasting.is_restore_in_progress());

    // The game selects the precomputed safe target after the timeout. The
    // old code treated this as manual takeover and lost protected recovery.
    shifter.on_gear_update(
        input, target, 0, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.14f, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    CHECK_EQ(tracker.metrics().restore_shifts, 1u);

    // The clutch sample predating the selected target cannot release it.
    shift_in_progress = false;
    requested_gear = 0;
    purpose = ShiftPurpose::none;
    coasting.update_restore_logic(
        input, target, false, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    coasting.observe_effective_clutch(1.0f, 2);
    coasting.update_restore_logic(
        input, target, false, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
}


TEST_CASE(shifter_restore_timeout_preserves_recovery_and_retries_only_after_fresh_clutch_readback)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.observe_effective_clutch(1.0f, 1);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);

    // Consume the clutch press and first gear-up press/release, so a later
    // "no pending command" assertion does not confuse a button release with
    // a duplicate command.
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);
    for (int i = 0; i < 120; ++i)
    {
        shifter.on_gear_update(
            input, 0, 0, 6, config, coasting, learner, tracker, quiet_log);
    }

    CHECK(!shifter.is_shift_in_progress());
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    CHECK_EQ(coasting.remembered_cruise_speed(), 22.0f);
    CHECK_EQ(coasting.restore_target_gear(), 6);
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(!coasting.is_restore_retry_exhausted());
    shift_in_progress = shifter.is_shift_in_progress();
    requested_gear = shifter.requested_gear();
    purpose = shifter.shift_purpose();
    shift_wait_updates = shifter.shift_wait_updates();

    // A timeout does not immediately retry from a cached clutch value.
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 300.0f);
    CHECK(!shift_in_progress);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);

    // Retry requires a sample received after the timeout and the one-second
    // backoff. It resumes the same saved target without starting a new session.
    coasting.observe_effective_clutch(1.0f, 2);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 60.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);
    CHECK_EQ(purpose, ShiftPurpose::restore);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
}

TEST_CASE(shifter_accepts_a_late_restore_acknowledgement_without_dropping_recovery)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    scs_input_event_t event{};

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, standard_powertrain());
    coasting.observe_effective_clutch(1.0f, 1);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);
    for (int i = 0; i < 120; ++i)
        shifter.on_gear_update(
            input, 0, 0, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK(coasting.is_restore_in_progress());
    shift_in_progress = shifter.is_shift_in_progress();
    requested_gear = shifter.requested_gear();
    purpose = shifter.shift_purpose();
    shift_wait_updates = shifter.shift_wait_updates();

    // The exact timed-out target arriving late is accepted as its delayed
    // acknowledgement, not mistaken for a driver override.
    shifter.on_gear_update(
        input, 1, 0, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    CHECK_EQ(coasting.remembered_cruise_speed(), 22.0f);

    // That late acknowledgement requires a newer clutch sample before step 2.
    coasting.update_restore_logic(
        input, 1, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 20.0f);
    CHECK(!shift_in_progress);
    coasting.observe_effective_clutch(1.0f, 2);
    coasting.update_restore_logic(
        input, 1, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 2);
    CHECK(input.is_clutch_held());
}

TEST_CASE(shifter_restore_retries_are_bounded_and_manual_gear_change_takes_over)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    scs_input_event_t event{};

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, standard_powertrain());

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    std::uint64_t clutch_sequence = 1;
    coasting.observe_effective_clutch(1.0f, clutch_sequence);

    for (unsigned failure = 0; failure < 3; ++failure)
    {
        coasting.update_restore_logic(
            input, 0, true, 6, config, quiet_log,
            shift_in_progress, requested_gear, purpose, shift_wait_updates,
            failure == 0 ? 2.0f : 60.0f);
        CHECK(shift_in_progress);
        CHECK_EQ(requested_gear, 1);
        CHECK(input.is_clutch_held());

        // Simulate the input pulse having reached SCS; its release is also
        // consumed before timing out so no old pulse can leak into a retry.
        if (failure == 0)
        {
            CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
            CHECK_EQ(event.input_index, 4u);
            CHECK(event.value_bool.value != 0);
        }
        CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);

        shifter.set_shift_in_progress(true);
        shifter.set_requested_gear(1);
        shifter.set_shift_purpose(ShiftPurpose::restore);
        for (int i = 0; i < 120; ++i)
            shifter.on_gear_update(
                input, 0, 0, 6, config, coasting, learner, tracker, quiet_log);

        CHECK(!shifter.is_shift_in_progress());
        CHECK(coasting.is_restore_in_progress());
        CHECK(input.is_clutch_held());

        if (failure < 2)
        {
            CHECK(!coasting.is_restore_retry_exhausted());
            coasting.observe_effective_clutch(1.0f, ++clutch_sequence);
            shift_in_progress = false;
            requested_gear = 0;
            purpose = ShiftPurpose::none;
        }
    }

    CHECK(coasting.is_restore_retry_exhausted());
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
    CHECK_EQ(coasting.remembered_cruise_speed(), 22.0f);
    shift_in_progress = shifter.is_shift_in_progress();
    requested_gear = shifter.requested_gear();
    purpose = shifter.shift_purpose();
    shift_wait_updates = shifter.shift_wait_updates();

    // Permanent failure never creates another automatic pulse, even after a
    // new clutch sample and a long elapsed interval.
    coasting.observe_effective_clutch(1.0f, ++clutch_sequence);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 300.0f);
    CHECK(!shift_in_progress);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);

    // Selecting a different gear is the explicit manual takeover path.
    const PowertrainContext safe_context = standard_powertrain();
    // Gear 6 is the exact precomputed restore target, so it is correctly
    // treated as a game-selected restore acknowledgement. Use adjacent
    // ratio-verified gear 5 to model an explicit manual takeover.
    shifter.on_gear_update(
        input, 5, 0, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.14f, safe_context);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_restore_retry_exhausted());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.remembered_cruise_speed(), 0.0f);
    CHECK_EQ(coasting.remembered_gear(), 5);
}

TEST_CASE(shifter_neutral_selection_aborts_exhausted_restore_and_releases_clutch)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, false, false, false,
        1, 6, config, quiet_log, context, true, false);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    // Gear 2 is ratio-backed but unsafe at this road speed; the controller
    // retains the protected clutch hold after rejecting this takeover.
    CHECK(!coasting.on_manual_override_during_restore(
        input, 2, 6, 18.14f, context, config, quiet_log));
    CHECK(coasting.is_restore_retry_exhausted());
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    // A later explicit transition from that forward gear to Neutral is safe
    // and must abort the exhausted recovery rather than leave dclutch stuck.
    shifter.on_gear_update(
        input, 0, 2, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.14f, context);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_restore_retry_exhausted());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.remembered_cruise_speed(), 0.0f);
}


TEST_CASE(shifter_restore_rejects_unsafe_manual_takeover_until_safe_gear_is_selected)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.observe_effective_clutch(1.0f, 1);
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 1);
    CHECK_EQ(purpose, ShiftPurpose::restore);
    CHECK(input.is_clutch_held());

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);
    shifter.on_gear_update(
        input, 2, 0, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.14f, context);

    const float unsafe_landing_rpm = context.calculate_engine_rpm(2, 18.14f);
    CHECK(unsafe_landing_rpm > context.rpm_limit);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(coasting.is_restore_in_progress());
    CHECK(coasting.is_restore_retry_exhausted());
    CHECK(input.is_clutch_held());
    CHECK_EQ(coasting.remembered_cruise_speed(), 22.0f);
    scs_input_event_t event{};
    // Retaining the clutch hold correctly queues the clutch press. It must not
    // queue a gear-up pulse for the unsafe gear-2 readback.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);
    // Clutch hold is a persistent state input, not a pulse. With it applied,
    // a later poll must not emit a gear-up event while recovery is locked.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // A later ratio-verified gear with a safe predicted RPM is an allowed
    // manual takeover and is the only path that releases the clutch hold.
    const float safe_landing_rpm = context.calculate_engine_rpm(5, 18.14f);
    CHECK(safe_landing_rpm > 0.0f);
    CHECK(safe_landing_rpm < context.rpm_limit - 150.0f);
    shifter.on_gear_update(
        input, 5, 2, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.14f, context);

    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_restore_retry_exhausted());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.remembered_gear(), 5);
    CHECK_EQ(coasting.remembered_cruise_speed(), 0.0f);
}


TEST_CASE(shifter_restore_rejects_moving_takeover_below_500_rpm_or_above_1700_rpm)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 3.0f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());

    CHECK(context.calculate_engine_rpm(6, 3.0f) < 500.0f);
    CHECK(!coasting.on_manual_override_during_restore(
        input, 6, 6, 3.0f, context, config, quiet_log));
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    const float safe_landing = context.calculate_engine_rpm(1, 3.0f);
    CHECK(safe_landing >= 500.0f);
    CHECK(safe_landing <= 1700.0f);
    CHECK(coasting.on_manual_override_during_restore(
        input, 1, 6, 3.0f, context, config, quiet_log));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    const float too_fast_landing = context.calculate_engine_rpm(4, 18.14f);
    CHECK(too_fast_landing > 1700.0f);
    CHECK(too_fast_landing < context.rpm_limit);
    CHECK(!coasting.on_manual_override_during_restore(
        input, 4, 6, 18.14f, context, config, quiet_log));
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    CHECK(coasting.on_manual_override_during_restore(
        input, 5, 6, 18.14f, context, config, quiet_log));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_restore_accepts_exact_500_rpm_if_under_the_upper_ceiling)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();
    constexpr float TWO_PI = 6.2831853f;
    const float speed_for_500_rpm =
        500.0f * TWO_PI * context.wheel_radius /
        (60.0f * context.get_ratio(6) * context.differential_ratio);
    const float landing = context.calculate_engine_rpm(6, speed_for_500_rpm);
    CHECK_NEAR(landing, 500.0f, 0.01f);

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, speed_for_500_rpm, 0.0f, false, false, false,
        1, 6, config, quiet_log, context, true, false);
    CHECK(coasting.is_restore_in_progress());
    CHECK(coasting.on_manual_override_during_restore(
        input, 6, 6, speed_for_500_rpm, context, config, quiet_log));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_restore_uses_engine_limit_minus_150_when_below_1700_rpm)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1500.0f;

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    const float rejected_rpm = context.calculate_engine_rpm(5, 18.14f);
    const float accepted_rpm = context.calculate_engine_rpm(6, 18.14f);
    CHECK(rejected_rpm > 1350.0f);
    CHECK(accepted_rpm >= 500.0f);
    CHECK(accepted_rpm <= 1350.0f);

    CHECK(!coasting.on_manual_override_during_restore(
        input, 5, 6, 18.14f, context, config, quiet_log));
    CHECK(input.is_clutch_held());
    CHECK(coasting.on_manual_override_during_restore(
        input, 6, 6, 18.14f, context, config, quiet_log));
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_restore_at_standstill_accepts_safe_lower_takeoff_gears)
{
    Config config;
    config.takeoff_gear = 2;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 0.0f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    // A verified first gear is safe at standstill even though the configured
    // takeoff selection is second gear.
    CHECK(context.has_ratio_for_gear(1));
    CHECK(coasting.on_manual_override_during_restore(
        input, 1, 6, 0.0f, context, config, quiet_log));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.remembered_gear(), 1);
}

TEST_CASE(shifter_restore_at_standstill_uses_the_active_dynamic_takeoff_ceiling)
{
    Config config;
    config.takeoff_gear = 2;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    coasting.set_remembered_cruise_speed(22.0f);
    // A dynamic/game-selected minimum of third gear is retained as the active
    // takeoff ceiling for this restore transaction.
    coasting.start_restore_if_needed(
        input, 0, 0.0f, 0.0f, true, true, false,
        3, 6, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    CHECK(!coasting.on_manual_override_during_restore(
        input, 4, 6, 0.0f, context, config, quiet_log));
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());

    // A lower verified gear remains safe, and the active third-gear ceiling
    // itself is also accepted.
    CHECK(coasting.on_manual_override_during_restore(
        input, 2, 6, 0.0f, context, config, quiet_log));
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
}
TEST_CASE(shifter_restore_rejects_non_finite_speed_even_for_ratio_backed_gear)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();
    coasting.set_remembered_cruise_speed(22.0f);
    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());

    CHECK(!coasting.on_manual_override_during_restore(
        input, 5, 6, std::numeric_limits<float>::quiet_NaN(),
        context, config, quiet_log));
    CHECK(coasting.is_restore_in_progress());
    CHECK(input.is_clutch_held());
}

TEST_CASE(coasting_recovery_respects_the_configured_engine_rpm_limit)
{
    Config config;
    CoastingController coasting;
    InputDevice input;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1500.0f;
    coasting.set_remembered_cruise_speed(22.0f);

    coasting.start_restore_if_needed(
        input, 0, 18.14f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);

    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 6);
    const float landing_rpm = context.calculate_engine_rpm(
        coasting.restore_target_gear(), 18.14f);
    CHECK(landing_rpm <= context.rpm_limit - 150.0f);
}

TEST_CASE(coasting_recovery_defers_when_no_ratio_backed_gear_is_safe)
{
    Config config;
    CoastingController coasting;
    InputDevice input;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1500.0f;
    coasting.set_remembered_cruise_speed(22.0f);

    coasting.start_restore_if_needed(
        input, 0, 30.0f, 0.2f, true, true, false,
        1, 6, config, quiet_log, context, true);

    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 0);
}

TEST_CASE(config_new_coasting_key_overrides_the_legacy_alias)
{
    Config config;
    std::istringstream input(
        "neutral_coasting_enabled=false\n"
        "in_gear_coasting_enabled=true\n");
    CHECK(config.load_from_stream(input));
    CHECK(config.in_gear_coasting_enabled);
}

TEST_CASE(coasting_selects_two_safe_lower_gears_without_entering_neutral)
{
    Config config;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));
    CHECK(coasting.is_in_gear_coasting());
    CHECK_EQ(coasting.remembered_gear(), 6);
    CHECK_EQ(coasting.coast_target_gear(), 4);
}

TEST_CASE(coasting_uses_only_the_number_of_safe_downshifts_available)
{
    Config config;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_coasting(
        6, 20.0f, 1337.0f, 1, 6, config, context, quiet_log));
    CHECK_EQ(coasting.coast_target_gear(), 5);
}

TEST_CASE(coasting_refuses_a_downshift_that_would_exceed_the_rpm_limit)
{
    Config config;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(!coasting.start_coasting(
        6, 30.0f, 2000.0f, 1, 6, config, context, quiet_log));
    CHECK(!coasting.is_in_gear_coasting());
}

TEST_CASE(coasting_does_not_start_while_cruise_control_is_active)
{
    Config config;
    config.coast_zero_throttle_delay_updates = 1;
    CoastingController coasting;
    coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config);

    CHECK(!coasting.should_start_coasting(
        false, 0.0f, false, 0.0f, 6, 10.0f,
        config, standard_powertrain(), true));
}

TEST_CASE(coasting_multi_step_downshift_uses_telemetry_acknowledgements)
{
    Config config;
    config.restore_wait_updates = 1;
    CoastingController coasting;
    InputDevice input;
    Shifter shifter;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));
    CHECK_EQ(coasting.coast_target_gear(), 4);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_gear_coasting(
        input, 6, 18.0f, 1200.0f, 1, 6, 0.0f, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates,
        context, 1.0f);

    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 4); // Final target; first keypress is 6 -> 5.
    CHECK_EQ(purpose, ShiftPurpose::coast_downshift);

    // Mirror Telemetry: the one adjacent gear-down pulse now targets gear 4.
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(requested_gear);
    shifter.set_shift_purpose(purpose);
    shifter.set_shift_wait_updates(shift_wait_updates);
    shifter.set_multi_shift_active(true, 6);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

    // The first acknowledgement queues the next step immediately, with no
    // extra coast-debounce or post-shift grace wait between gears.
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.0f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 0);

    // Final acknowledgement completes two steps and records gear 4.
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.0f, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_downshifts, 2u);
    CHECK_EQ(coasting.remembered_gear(), 4);

    shift_in_progress = shifter.is_shift_in_progress();
    requested_gear = shifter.requested_gear();
    purpose = shifter.shift_purpose();
    shift_wait_updates = shifter.shift_wait_updates();
    coasting.update_gear_coasting(
        input, 4, 18.0f, context.calculate_engine_rpm(4, 18.0f),
        1, 6, 0.0f, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates,
        context, 1.0f);
    CHECK(!coasting.is_in_gear_coasting());
    CHECK_EQ(coasting.coast_target_gear(), 0);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(telemetry_trace_recorder_writes_jsonl_context_events_and_rotates_the_previous_capture)
{
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() / "ecodrive_trace_recorder_test";
    std::filesystem::create_directories(directory);
    const std::filesystem::path path = directory / "ecodrive-trace.jsonl";
    const std::filesystem::path previous =
        directory / "ecodrive-trace.jsonl.previous";
    std::filesystem::remove(path);
    std::filesystem::remove(previous);

    {
        std::ofstream old_capture(path, std::ios::binary);
        old_capture << "old trace";
    }
    {
        std::ofstream old_previous(previous, std::ios::binary);
        old_previous << "obsolete previous trace";
    }

    TelemetryTraceRecorder recorder;
    CHECK(recorder.start(path.string(), "build-\"trace", 16384, 1));
    CHECK(recorder.is_open());
    TelemetryTraceFrame frame;
    frame.frame_index = 7;
    frame.elapsed_updates = 1.0f;
    frame.status = "active\nframe";
    frame.truck_id = "truck-\"id";
    frame.truck_brand = "Volvo";
    frame.truck_name = "FH \\ Euro 6";
    frame.forward_gears = 2;
    frame.forward_ratios[0] = 12.1f;
    frame.forward_ratios[1] = 1.0f;
    frame.forward_ratio_count = 2;
    frame.differential_ratio = 2.85f;
    frame.rpm_limit = 2300.0f;
    frame.rpm = 1250.0f;
    frame.speed_mps = 22.5f;
    frame.gear = 12;
    frame.previous_gear = 11;
    frame.driver_throttle_available = true;
    frame.driver_throttle_fresh = true;
    frame.cruise_available = true;
    frame.cruise_fresh = true;
    frame.speed_limit_available = true;
    frame.speed_limit_fresh = true;
    frame.grade_available = true;
    frame.grade_fresh = true;
    frame.retarder_available = true;
    frame.retarder_fresh = true;
    frame.motor_brake_available = true;
    frame.motor_brake_fresh = true;
    frame.required_telemetry_ready = true;
    frame.shift_in_progress = true;
    frame.requested_gear = 12;
    frame.shift_purpose = 5;
    frame.config.telemetry_trace_enabled = true;
    frame.config.telemetry_trace_max_file_mb = 16;
    frame.input_event_count = 2;
    frame.input_events[0] = {41, 5, true};
    frame.input_events[1] = {42, 5, false};

    CHECK(recorder.write_frame(std::move(frame)));
    recorder.stop();
    CHECK_EQ(recorder.frames_written(), 1u);
    CHECK(!recorder.failed());
    CHECK(!recorder.is_open());
    CHECK(std::filesystem::exists(previous));
    {
        std::ifstream rotated(previous, std::ios::binary);
        const std::string rotated_contents(
            (std::istreambuf_iterator<char>(rotated)),
            std::istreambuf_iterator<char>());
        CHECK(rotated_contents == "old trace");
    }

    std::ifstream saved(path, std::ios::binary);
    CHECK(saved.is_open());
    const std::string contents(
        (std::istreambuf_iterator<char>(saved)),
        std::istreambuf_iterator<char>());
    saved.close();
    CHECK(contents.find("\"type\":\"session\"") != std::string::npos);
    CHECK(contents.find("\"build_id\":\"build-\\\"trace\"") != std::string::npos);
    CHECK(contents.find("\"frame\":7") != std::string::npos);
    CHECK(contents.find("\"status\":\"active\\nframe\"") != std::string::npos);
    CHECK(contents.find("\"id\":\"truck-\\\"id\"") != std::string::npos);
    CHECK(contents.find("\"name\":\"FH \\\\ Euro 6\"") != std::string::npos);
    CHECK(contents.find("\"required_ready\":true") != std::string::npos);
    CHECK(contents.find("\"cruise\":true") != std::string::npos);
    CHECK(contents.find("\"speed_limit\":true") != std::string::npos);
    CHECK(contents.find("\"grade\":true") != std::string::npos);
    CHECK(contents.find("\"retarder\":true") != std::string::npos);
    CHECK(contents.find("\"motor_brake\":true") != std::string::npos);
    CHECK(contents.find("\"shift_purpose\":5") != std::string::npos);
    CHECK(contents.find("\"name\":\"transemi\"") != std::string::npos);
    CHECK(contents.find("\"pressed\":false") != std::string::npos);
    CHECK(contents.find("\"type\":\"end\",\"frames\":1") != std::string::npos);

    std::filesystem::remove_all(directory);
}

TEST_CASE(telemetry_trace_recorder_stops_at_its_byte_limit_without_exceeding_it)
{
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() / "ecodrive_trace_limit_test";
    std::filesystem::create_directories(directory);
    const std::filesystem::path path = directory / "capture.jsonl";
    std::filesystem::remove(path);
    std::filesystem::remove(path.string() + ".previous");

    TelemetryTraceRecorder recorder;
    CHECK(recorder.start(path.string(), "test", 512, 1));
    CHECK(recorder.bytes_written() <= 512u);

    TelemetryTraceFrame frame;
    frame.frame_index = 1;
    frame.status = "active";
    frame.truck_name.assign(4096, 'X');
    CHECK(recorder.write_frame(std::move(frame)));
    recorder.stop();
    CHECK(recorder.size_limit_reached());
    CHECK(!recorder.failed());
    CHECK(!recorder.is_open());
    CHECK_EQ(recorder.frames_written(), 0u);

    CHECK(std::filesystem::file_size(path) <= 512u);
    {
        std::ifstream capped(path, std::ios::binary);
        const std::string contents(
            (std::istreambuf_iterator<char>(capped)),
            std::istreambuf_iterator<char>());
        CHECK(contents.find("\"type\":\"end\",\"frames\":0") != std::string::npos);
    }

    // A user-triggered restart after disabling/re-enabling tracing clears the
    // old cap state and rotates the partial capture rather than staying stuck.
    CHECK(recorder.start(path.string(), "retry", 8192, 1));
    CHECK(!recorder.size_limit_reached());
    TelemetryTraceFrame retry_frame;
    retry_frame.frame_index = 1;
    retry_frame.status = "retry";
    CHECK(recorder.write_frame(std::move(retry_frame)));
    recorder.stop();
    CHECK_EQ(recorder.frames_written(), 1u);
    CHECK(!recorder.failed());
    CHECK(std::filesystem::exists(path.string() + ".previous"));

    std::filesystem::remove_all(directory);
}

TEST_CASE(telemetry_trace_rotation_failure_preserves_both_existing_captures)
{
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() / "ecodrive_trace_rotation_failure_test";
    std::filesystem::create_directories(directory);
    const std::filesystem::path path = directory / "capture.jsonl";
    const std::filesystem::path previous =
        directory / "capture.jsonl.previous";
    const std::filesystem::path stale_rotation =
        directory / "capture.jsonl.previous.rotate-old";
    {
        std::ofstream current(path, std::ios::binary);
        current << "current trace must survive";
    }
    {
        std::ofstream backup(previous, std::ios::binary);
        backup << "previous trace must survive";
    }
    {
        // A stale temporary backup simulates a failed/unfinished previous
        // rotation. The writer must fail without deleting either real file.
        std::ofstream stale(stale_rotation, std::ios::binary);
        stale << "stale rotation sentinel";
    }

    TelemetryTraceRecorder recorder;
    CHECK(recorder.start(path.string(), "rotation-failure", 8192, 1));
    recorder.stop();
    CHECK(recorder.failed());
    CHECK(recorder.last_error().find("preserve previous trace backup") != std::string::npos);

    const auto read_file = [](const std::filesystem::path& file)
    {
        std::ifstream input(file, std::ios::binary);
        return std::string(
            (std::istreambuf_iterator<char>(input)),
            std::istreambuf_iterator<char>());
    };
    CHECK(read_file(path) == "current trace must survive");
    CHECK(read_file(previous) == "previous trace must survive");
    CHECK(read_file(stale_rotation) == "stale rotation sentinel");

    std::filesystem::remove_all(directory);
}

TEST_CASE(input_device_trace_ring_records_emitted_presses_releases_and_overflow)
{
    InputDevice input;
    scs_input_event_t event{};

    for (unsigned pulse = 0; pulse < 40; ++pulse)
    {
        CHECK(input.request_command(InputDevice::Command::gear_up));
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 1);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);
    }

    InputEventRecord events[64]{};
    std::uint64_t dropped = 0;
    const std::size_t count =
        input.drain_emitted_events(events, 64, dropped);
    CHECK_EQ(count, 64u);
    CHECK_EQ(dropped, 16u);
    CHECK_EQ(events[0].sequence, 17u);
    CHECK_EQ(events[63].sequence, 80u);
    CHECK(events[0].pressed);
    CHECK(!events[1].pressed);
    CHECK(events[62].pressed);
    CHECK(!events[63].pressed);
    CHECK_EQ(events[0].input_index, 0u);
    CHECK_EQ(events[63].input_index, 0u);

    const std::size_t drained_again =
        input.drain_emitted_events(events, 64, dropped);
    CHECK_EQ(drained_again, 0u);
    CHECK_EQ(dropped, 0u);
}

TEST_CASE(input_device_activation_preserves_a_command_queued_before_first_activation)
{
    InputDevice input;
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);

    // Registration occurs before SCS reports the first active transition.
    // The queued command is intentional and must not be discarded by
    // activation itself.
    CHECK(input.request_command(InputDevice::Command::gear_up));
    host.set_active(true);

    scs_input_event_t event{};
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(input_device_deactivation_cancels_queued_commands_and_releases_a_pressed_button_on_reactivation)
{
    InputDevice input;
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    scs_input_event_t event{};
    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);

    // SCS deactivates the device while the gear-up pulse is still held.
    host.set_active(false);
    CHECK(input.is_inactive());
    CHECK(!input.request_command(InputDevice::Command::gear_down));
    CHECK(!input.request_priority_gear_step(InputDevice::Command::gear_down));
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The pending release is retained across deactivation and emitted before
    // any new command after activation.
    host.set_active(true);
    CHECK(!input.is_inactive());
    CHECK_EQ(
        host.poll(event,
            SCS_INPUT_EVENT_CALLBACK_FLAG_first_after_activation |
            SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // A fresh command is accepted normally after activation.
    CHECK(input.request_command(InputDevice::Command::gear_down));
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(input_device_deactivation_releases_a_held_clutch_when_device_reactivates)
{
    InputDevice input;
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    scs_input_event_t event{};
    input.set_clutch_hold(true);
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK(input.is_clutch_held());

    host.set_active(false);
    CHECK(input.is_inactive());
    CHECK(!input.is_clutch_held());

    host.set_active(true);
    CHECK_EQ(
        host.poll(event,
            SCS_INPUT_EVENT_CALLBACK_FLAG_first_after_activation |
            SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(!input.is_clutch_held());

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(input_device_shutdown_is_idempotent_and_allows_clean_reregistration)
{
    InputDevice input;
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    CHECK(input.request_command(InputDevice::Command::gear_up));
    input.set_clutch_hold(true);
    input.shutdown();
    CHECK(input.is_inactive());
    CHECK(!input.request_command(InputDevice::Command::gear_down));
    input.shutdown();

    scs_input_event_t event{};
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The SDK calls scs_input_init again after a later input lifecycle. The
    // same object must be reusable with no old input or clutch state.
    host.registered = false;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);
    CHECK(input.request_command(InputDevice::Command::gear_down));
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(telemetry_frame_orchestration_pauses_when_scs_input_device_deactivates)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    fixture.input_host.set_active(false);
    CHECK(fixture.input.is_inactive());

    // Even current telemetry cannot cause more input while the semantic
    // device is inactive.
    fixture.emit_required_samples(
        1900.0f, 15.1f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_frame_end());
    scs_input_event_t inactive_event{};
    CHECK_EQ(
        fixture.input_host.poll(inactive_event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("semantic input device inactive; automatic control paused") != std::string::npos;
        }));

    // Once SCS activates the device and fresh telemetry arrives, automatic
    // shifting resumes without a stale pre-pause command.
    fixture.input_host.set_active(true);
    fixture.emit_required_samples(
        1000.0f, 15.2f, 0.0f, 0.0f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_frame_end());
    scs_input_event_t event{};
    CHECK_EQ(
        fixture.input_host.poll(event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message) {
            return message.find("semantic input device active again; automatic control resumed") != std::string::npos;
        }));
}

// -----------------------------------------------------------------------------
// SCS input command queue and single-step priority recovery delivery.
// -----------------------------------------------------------------------------

TEST_CASE(input_device_logs_semantic_gearup_press_and_release)
{
    InputDevice input;
    scs_input_event_t event{};
    std::vector<std::string> messages;
    input.set_logger([&messages](const char* message)
    {
        messages.emplace_back(message);
    });

    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    // The press remains active for the rest of this frame.
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
    // The release is emitted on the first callback of the next frame.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    CHECK_EQ(messages.size(), 2u);
    CHECK_EQ(messages[0], std::string("EcoDrive: INPUT gearup -> PRESS"));
    CHECK_EQ(messages[1], std::string("EcoDrive: INPUT gearup -> RELEASE"));
}

TEST_CASE(input_device_releases_each_single_command)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK(!input.request_command(InputDevice::Command::gear_down));

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);

    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(input_device_priority_recovery_gear_step_bypasses_cruise_resume_gate)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::cruise_resume));
    CHECK(!input.request_command(InputDevice::Command::gear_up));
    CHECK(input.request_priority_gear_step(InputDevice::Command::gear_up));

    // Priority recovery can issue one step before cruise-resume retry events.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(input_device_cancel_gear_command_clears_unconsumed_priority_and_normal_commands)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::gear_up));
    input.cancel_gear_command();
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    CHECK(input.request_priority_gear_step(InputDevice::Command::gear_down));
    input.cancel_gear_command();
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(input_device_clutch_hold_emits_state_changes)
{
    InputDevice input;
    scs_input_event_t event{};
    input.set_clutch_hold(true);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK(input.is_clutch_held());

    input.set_clutch_hold(false);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(input_device_gearbox_mode_toggle_emits_transemi_press_and_release)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));
    CHECK(!input.request_command(InputDevice::Command::gearbox_mode_toggle));
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 0u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 1u);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(input_device_gear_drive_emits_geardrive_press_and_release)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::gear_drive));
    CHECK(!input.request_command(InputDevice::Command::gear_drive));
    CHECK_EQ(input.gear_drive_press_count(), 0u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(input.gear_drive_press_count(), 1u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(input_device_deactivation_discards_all_unemitted_command_slots)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    const std::uint64_t generation = input.inactivity_generation();
    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK(input.request_command(InputDevice::Command::cruise_resume));
    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));
    CHECK(input.request_command(InputDevice::Command::gear_drive));

    host.set_active(false);
    CHECK_EQ(input.inactivity_generation(), generation + 1);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Repeated inactive/active cycles must not replay any part of the old work.
    host.set_active(true);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    host.set_active(false);
    CHECK_EQ(input.inactivity_generation(), generation + 2);
    host.set_active(true);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(input_device_deactivation_discards_unemitted_priority_gear_step)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    CHECK(input.request_priority_gear_step(InputDevice::Command::gear_down));
    host.set_active(false);
    host.set_active(true);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(input_device_deactivation_preserves_only_release_of_already_emitted_press)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));
    CHECK(input.request_command(InputDevice::Command::gear_drive));

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);

    // The mode-toggle press has reached SCS; Drive has not.
    host.set_active(false);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    host.set_active(true);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(input_device_deactivation_clears_unemitted_clutch_but_releases_applied_clutch)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    scs_input_event_t event{};
    input.set_clutch_hold(true);
    host.set_active(false);
    host.set_active(true);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    input.set_clutch_hold(true);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);

    host.set_active(false);
    host.set_active(true);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(telemetry_clears_transient_control_state_after_brief_input_inactivity)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    // Telemetry does not see an inactive frame here. The generation marker
    // must still force a reset before control can resume.
    fixture.input_host.set_active(false);
    fixture.input_host.set_active(true);
    fixture.emit_required_samples(
        1200.0f, 18.0f, 0.0f, 0.0f, 0.0f, 6, 0.0f);
    CHECK(fixture.host.emit_frame_end());

    CHECK(std::any_of(
        fixture.host.log_messages.begin(), fixture.host.log_messages.end(),
        [](const std::string& message)
        {
            return message.find("input inactivity discarded unsent commands and transient gearbox/coasting state") != std::string::npos;
        }));
}

TEST_CASE(input_device_cancel_pending_commands_can_explicitly_preserve_handoff_inputs)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));
    input.cancel_pending_commands(); // Temporary inactive/engine-stop path.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    CHECK(input.request_command(InputDevice::Command::gear_drive));
    input.cancel_pending_commands();
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 0);

    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));
    CHECK(input.request_command(InputDevice::Command::gear_drive));
    input.cancel_pending_commands(false, false); // Input API/new telemetry lifecycle.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}
TEST_CASE(input_device_stops_cruise_resume_retries_when_cruise_is_confirmed)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::cruise_resume));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);

    input.notify_cruise_active();
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(input_device_cruise_resume_retries_stop_when_active_telemetry_arrives)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::cruise_resume));

    // The first callback starts the delayed retry sequence.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK_EQ(event.value_bool.value, 1);

    // Cruise becomes active while the current press is still held. The
    // notification cancels future retries but must not suppress the release.
    input.notify_cruise_active();
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK_EQ(event.value_bool.value, 0);

    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Normal gear commands are unblocked once cruise activation is confirmed.
    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
}

TEST_CASE(input_device_cruise_activation_cancels_a_queued_unsent_resume)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::cruise_resume));
    input.notify_cruise_active();

    // The pending resume is discarded before it can start a retry sequence.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(input.request_command(InputDevice::Command::gear_down));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
}

TEST_CASE(input_device_cruise_resume_blocks_normal_gear_commands)
{
    InputDevice input;
    scs_input_event_t event{};

    CHECK(input.request_command(InputDevice::Command::cruise_resume));
    CHECK(!input.request_command(InputDevice::Command::gear_up));
    CHECK(!input.request_command(InputDevice::Command::gear_down));
    CHECK(!input.request_command(InputDevice::Command::neutral));

    // The first callback starts the protected retry sequence and observes its
    // intentional one-update delay.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Retry timing is monotonic-clock based rather than callback-count based.
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
}

// -----------------------------------------------------------------------------
// Shifter decision logic, automatic downshift strategies and burst confirmation.
// -----------------------------------------------------------------------------


void simulate_failed_cruise_economy_upshift(
    Shifter& shifter,
    InputDevice& input,
    Config& config,
    AdaptiveLearner& learner,
    const PowertrainContext& context,
    bool cancel_learning_observation = false)
{
    TripTracker tracker;
    CoastingController coasting;
    constexpr float initial_speed = 20.0f;
    constexpr float loaded_throttle = 0.25f;
    const float source_rpm = context.calculate_engine_rpm(4, initial_speed);

    shifter.update_automatic_shifter(
        input, 4, source_rpm, initial_speed, 0.0f, loaded_throttle, 0.0f,
        true, initial_speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(shifter.requested_gear(), 5);

    // Consume the scheduled gear-up input and its release before simulating
    // telemetry acknowledgement, just as the SCS input callback would.
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner,
        tracker, quiet_log);

    if (cancel_learning_observation)
    {
        CHECK(learner.is_observation_pending());
        learner.cancel_observation();
    }

    const float target_rpm = context.calculate_engine_rpm(5, 19.8f);
    shifter.on_speed_sample(
        19.8f, -0.2f, loaded_throttle, initial_speed, 5, target_rpm,
        config, learner, quiet_log, 1.0f, context.rpm_limit, context);
}

TEST_CASE(shifter_does_not_schedule_normal_shift_during_sequential_restore)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    coasting.set_restore_in_progress(true);
    shifter.update_automatic_shifter(
        input, 4, 1500.0f, 12.0f, 0.0f, 0.50f, 0.0f,
        false, 0.0f, true, 5, true, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_cruise_economy_rejection_block_clears_when_cruise_is_disabled)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 4.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);
    shifter.on_rpm_tick(25.0f); // Expire only the post-shift cooldown.

    shifter.on_cruise_changed(20.0f, 0.0f, config, quiet_log);
    shifter.on_cruise_changed(0.0f, 20.0f, config, quiet_log);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 19.8f), 19.8f,
        0.0f, 0.25f, 0.0f, true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
}

TEST_CASE(shifter_cruise_economy_block_clears_after_cumulative_one_kmh_target_steps)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 4.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);
    shifter.on_rpm_tick(25.0f);
    // A cruise target change while still active clears the five-second hill
    // hold, not just the per-gear failed-ratio retry block.
    constexpr float one_kmh_mps = 1.0f / 3.6f;
    const float first_target = 20.0f + one_kmh_mps;
    const float second_target = 20.0f + 2.0f * one_kmh_mps;

    // One 1 km/h set-speed step is below the 0.50 m/s threshold and should
    // preserve the failed-ratio and uphill safety holds.
    shifter.on_cruise_changed(20.0f, first_target, config, quiet_log);
    shifter.on_speed_sample(
        20.1f, 0.0f, 0.25f, first_target, 4,
        context.calculate_engine_rpm(4, 20.1f),
        config, learner, quiet_log);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 20.1f), 20.1f,
        0.0f, 0.25f, 0.0f, true, first_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());

    // The second 1 km/h step crosses the threshold relative to the retained
    // reference, clearing every stale hold even though each individual step
    // was smaller than 0.50 m/s.
    shifter.on_cruise_changed(first_target, second_target, config, quiet_log);
    shifter.on_speed_sample(
        20.1f, 0.0f, 0.25f, second_target, 4,
        context.calculate_engine_rpm(4, 20.1f),
        config, learner, quiet_log);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 20.1f), 20.1f,
        0.0f, 0.25f, 0.0f, true, second_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
}

TEST_CASE(shifter_cruise_economy_rejection_block_survives_return_downshift_but_clears_when_rejected_gear_is_selected)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 4.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);
    shifter.on_rpm_tick(25.0f);

    // Returning to the source gear is the expected recovery path. Preserve
    // the block so the same failed gear is not immediately selected again.
    TripTracker tracker;
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 19.8f), 19.8f,
        0.0f, 0.25f, 0.0f, true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());

    // A driver-selected move into the rejected gear invalidates that old
    // block. A later automatic attempt is allowed to try it again.
    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log);
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 19.8f), 19.8f,
        0.0f, 0.25f, 0.0f, true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
}

TEST_CASE(shifter_cruise_economy_rejection_block_survives_plugin_ack_into_rejected_gear)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    TripTracker tracker;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 4.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);
    shifter.on_rpm_tick(25.0f); // Expire only the post-shift cooldown.

    // Return below the rejected gear. The rejection must remain active.
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log);

    // Simulate an EcoDrive-initiated shift from another rule completing in
    // the previously rejected gear. This is not a driver selection and must
    // not erase the cruise-economy rejection.
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_shift_wait_updates(0.0f);
    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log);

    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log);
    shifter.on_rpm_tick(25.0f);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 19.8f), 19.8f,
        0.0f, 0.25f, 0.0f, true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());

    // An external selection into the blocked gear is an explicit driver
    // choice and may clear the old rejection, preserving the existing rule.
    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log);
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 19.8f), 19.8f,
        0.0f, 0.25f, 0.0f, true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
}

TEST_CASE(shifter_cruise_economy_rejection_block_is_independent_of_cancelled_learning_observation)
{
    Config config;
    config.adaptive_learning_enabled = true;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context, true);
    shifter.on_rpm_tick(25.0f);
    shifter.update_automatic_shifter(
        input, 4, context.calculate_engine_rpm(4, 19.8f), 19.8f,
        0.0f, 0.25f, 0.0f, true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(post_neutral_recovery_hold_diagnostics_are_rate_limited)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message) {
        messages.emplace_back(message);
    };

    // No ratio metadata means no candidate can be proven safe at both speeds.
    coasting.set_post_neutral_recovery(true);
    for (int i = 0; i < 60; ++i)
    {
        shifter.on_rpm_tick();
        shifter.update_automatic_shifter(
            input, 3, 1500.0f, 12.0f, 0.0f, 0.0f, 0.0f,
            true, 18.0f, false, 1, false, 6,
            config, coasting, learner, logger, PowertrainContext{});
    }

    const auto count_hold_messages = [&messages]() {
        return std::count_if(
            messages.begin(), messages.end(),
            [](const std::string& message) {
                return message.find("cruise recovery held") != std::string::npos;
            });
    };
    CHECK_EQ(count_hold_messages(), 1);

    // After the configured 120-update interval, one concise reminder is
    // emitted; the 60-frame burst no longer floods the log.
    for (int i = 0; i < 70; ++i)
    {
        shifter.on_rpm_tick();
        shifter.update_automatic_shifter(
            input, 3, 1500.0f, 12.0f, 0.0f, 0.0f, 0.0f,
            true, 18.0f, false, 1, false, 6,
            config, coasting, learner, logger, PowertrainContext{});
    }
    CHECK_EQ(count_hold_messages(), 2);
}

TEST_CASE(cruise_torque_demand_alone_does_not_trigger_load_downshift)
{
    Config config;
    config.load_downshift_rpm = 1100.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    constexpr float speed = 15.0f;
    constexpr float cruise_target = 15.0f;
    constexpr float low_rpm = 1000.0f;

    // Cruise is applying substantial effective throttle, but speed is stable.
    // This was the logged 12->11->12 hunting trigger: torque demand alone
    // must not be interpreted as a ratio that cannot maintain road speed.
    for (int i = 0; i < 30; ++i)
        shifter.on_speed_sample(
            speed, 0.0f, 0.80f, cruise_target, 6, low_rpm,
            config, learner, quiet_log);

    shifter.update_automatic_shifter(
        input, 6, low_rpm, speed, 0.0f, 0.80f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(cruise_stable_low_throttle_does_not_trigger_generic_low_rpm_downshift)
{
    Config config;
    config.multi_upshift_enabled = false;
    config.cruise_economy_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    constexpr float speed = 15.0f;
    constexpr float low_rpm = 1000.0f;
    constexpr float low_throttle = 0.09f;

    // Reproduce ecodrive16: cruise is active, speed is steady, but the game
    // reports a small effective throttle value that previously tripped LOW RPM.
    for (int i = 0; i < 30; ++i)
        shifter.on_speed_sample(
            speed, 0.0f, low_throttle, speed, 6, low_rpm,
            config, learner, quiet_log);

    shifter.update_automatic_shifter(
        input, 6, low_rpm, speed, 0.0f, low_throttle, 0.0f,
        true, speed, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(cruise_load_downshift_remains_available_after_sustained_speed_loss)
{
    Config config;
    config.load_downshift_rpm = 1100.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    constexpr float cruise_target = 15.0f;
    constexpr float low_rpm = 1000.0f;

    // Genuine sustained speed loss under cruise torque demand remains a
    // protective reason to downshift; it is not disabled wholesale.
    for (int i = 0; i < 12; ++i)
        shifter.on_speed_sample(
            15.0f - 0.06f * static_cast<float>(i + 1), -0.06f,
            0.80f, cruise_target, 6, low_rpm,
            config, learner, quiet_log);

    shifter.update_automatic_shifter(
        input, 6, low_rpm, 14.28f, -0.06f, 0.80f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK(shifter.requested_gear() >= 1);
    CHECK(shifter.requested_gear() < 6);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::load_downshift);
}

TEST_CASE(shifter_logs_context_when_cruise_economy_ratio_loses_speed)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    PowertrainContext context = standard_powertrain();
    // A downhill sample allows the economy upshift to begin; active retarder
    // and motor-brake states would correctly block an upshift before logging.
    context.grade_percent = -4.5f;
    context.cargo_mass_kg = 28500.0f;
    context.retarder_level = 0;
    context.motor_brake_active = false;
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };

    const float rpm = context.calculate_engine_rpm(5, 20.0f);
    shifter.update_automatic_shifter(
        input, 4, rpm, 20.0f, 0.0f, 0.20f, 0.0f,
        true, 20.0f, true, 1, false, 6,
        config, coasting, learner, logger, context,
        1.0f, -1.0f, 0, 0.12f, true);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(shifter.requested_gear(), 5);

    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, logger,
        1.0f);
    CHECK(!shifter.is_shift_in_progress());

    // In the telemetry loop the gear acknowledgement is processed after
    // the frame's speed sample, so rejection is evaluated on the next frame.
    shifter.on_rpm_tick();
    shifter.on_speed_sample(
        19.80f, -0.20f, 0.20f, 20.0f, 5, rpm,
        config, learner, logger, 1.0f, context.rpm_limit);

    const auto diagnostic = std::find_if(
        messages.begin(), messages.end(),
        [](const std::string& value)
        {
            return value.find("cruise economy rejected gear 4 -> 5") != std::string::npos;
        });
    CHECK(diagnostic != messages.end());
    if (diagnostic != messages.end())
    {
        CHECK(diagnostic->find("start 20.00") != std::string::npos);
        CHECK(diagnostic->find("loss 0.20 m/s") != std::string::npos);
        CHECK(diagnostic->find("throttle sim 0.20 / pedal 0.12") != std::string::npos);
        CHECK(diagnostic->find("RPM ") != std::string::npos);
        CHECK(diagnostic->find("grade -4.5%") != std::string::npos);
        CHECK(diagnostic->find("cargo 28500 kg") != std::string::npos);
        CHECK(diagnostic->find("retarder 0") != std::string::npos);
        CHECK(diagnostic->find("motor brake OFF") != std::string::npos);
        CHECK(diagnostic->find("cruise target 20.00 -> 20.00 m/s") != std::string::npos);
        CHECK(diagnostic->find("retry block 240") != std::string::npos);
    }
}


TEST_CASE(shifter_holds_upshifts_for_five_seconds_after_a_bad_upshift_on_a_hill)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 4.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);

    const float speed = 19.8f;
    const float sixth_gear_rpm = context.calculate_engine_rpm(6, speed);
    CHECK(sixth_gear_rpm > config.cruise_economy_min_rpm);

    // 299/300 update-equivalents is still inside the five-second hill hold.
    shifter.on_rpm_tick(299.0f);
    shifter.update_automatic_shifter(
        input, 5, sixth_gear_rpm, speed, 0.0f, 0.20f, 0.0f,
        true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The final update expires the hold, allowing the next safe ratio attempt.
    shifter.on_rpm_tick(1.0f);
    shifter.update_automatic_shifter(
        input, 5, sixth_gear_rpm, speed, 0.0f, 0.20f, 0.0f,
        true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
}

TEST_CASE(shifter_hill_upshift_cooldown_does_not_block_protective_downshifts)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);

    const float speed = 19.8f;
    const float low_rpm = 850.0f;
    for (int i = 0; i < 5; ++i)
        shifter.on_speed_sample(
            speed, 0.0f, 0.20f, 0.0f, 6, low_rpm,
            config, learner, quiet_log, 1.0f, context.rpm_limit, context);

    shifter.update_automatic_shifter(
        input, 6, low_rpm, speed, 0.0f, 0.20f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK(shifter.requested_gear() < 6);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::automatic);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
}

TEST_CASE(shifter_blocks_cruise_economy_upshift_when_next_gear_would_land_below_economy_floor)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    constexpr float speed = 10.0f;
    const float current_gear_rpm = context.calculate_engine_rpm(4, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(5, speed);
    CHECK(current_gear_rpm >= config.cruise_economy_min_rpm);
    CHECK(next_gear_rpm < config.cruise_economy_min_rpm);

    shifter.update_automatic_shifter(
        input, 4, current_gear_rpm, speed, 0.0f, 0.20f, 0.0f,
        true, speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}


TEST_CASE(shifter_allows_safe_cruise_acceleration_upshift_before_reaching_target)
{
    Config config;
    config.adaptive_learning_enabled = false;
    // The configured normal threshold is intentionally higher than the
    // observed current RPM: strong cruise acceleration must use its economy
    // floor and ratio-backed landing check instead.
    config.upshift_rpm = 1350.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context;
    context.differential_ratio = 2.73f;
    context.wheel_radius = 0.5f;
    context.rpm_limit = 2300.0f;
    context.forward_ratios = {
        15.0f, 11.638f, 9.024f, 7.035f, 5.644f, 4.400f,
        3.393f, 2.645f, 2.051f, 1.599f, 1.283f, 1.000f
    };

    // Mirrors the New Actros 11th->12th ratio pair from ecodrive13.log:
    // the next gear lands just above 1000 RPM while current RPM is below 1350.
    constexpr float speed = 19.5f;
    constexpr float cruise_target = 22.22f;
    constexpr float speed_delta = 0.02f;
    constexpr float throttle = 0.80f;
    const float current_gear_rpm = context.calculate_engine_rpm(11, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(12, speed);
    CHECK(speed < cruise_target - 0.5f);
    CHECK(current_gear_rpm < config.upshift_rpm);
    CHECK(current_gear_rpm > config.cruise_economy_min_rpm);
    CHECK(next_gear_rpm >= config.cruise_economy_min_rpm);
    CHECK(next_gear_rpm < config.cruise_economy_min_rpm + 75.0f);

    shifter.update_automatic_shifter(
        input, 11, current_gear_rpm, speed, speed_delta, throttle, 0.0f,
        true, cruise_target, true, 1, false, 12,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 12);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
}


TEST_CASE(shifter_keeps_current_cruise_gear_when_speed_is_falling_under_load)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    constexpr float speed = 16.0f;
    constexpr float cruise_target = 18.0f;
    const float current_gear_rpm = context.calculate_engine_rpm(4, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(5, speed);
    CHECK(current_gear_rpm >= config.upshift_rpm + 150.0f);
    CHECK(next_gear_rpm >= config.cruise_economy_min_rpm + 75.0f);

    // High engine speed is not enough on its own: a loaded truck that is
    // losing road speed must keep the ratio that is still pulling it.
    shifter.update_automatic_shifter(
        input, 4, current_gear_rpm, speed, -0.01f, 0.80f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_allows_early_cruise_upshift_without_extra_landing_reserve)
{
    Config config;
    config.adaptive_learning_enabled = false;
    config.cruise_economy_min_rpm = 1200.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    constexpr float speed = 18.8f;
    constexpr float cruise_target = 22.0f;
    const float current_gear_rpm = context.calculate_engine_rpm(5, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(6, speed);
    CHECK(current_gear_rpm >= config.upshift_rpm + 150.0f);
    CHECK(next_gear_rpm >= config.cruise_economy_min_rpm);
    CHECK(next_gear_rpm < config.cruise_economy_min_rpm + 75.0f);

    // A landing just above the economy floor is safe. The old extra 75 RPM
    // reserve unnecessarily kept the current gear during cruise acceleration.
    shifter.update_automatic_shifter(
        input, 5, current_gear_rpm, speed, 0.02f, 0.80f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
}


TEST_CASE(shifter_blocks_early_cruise_upshift_when_landing_is_below_adaptive_floor)
{
    Config config;
    config.adaptive_learning_enabled = false;
    config.cruise_economy_min_rpm = 1200.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    constexpr float speed = 17.8f;
    constexpr float cruise_target = 22.0f;
    const float current_gear_rpm = context.calculate_engine_rpm(5, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(6, speed);
    CHECK(current_gear_rpm > config.upshift_rpm);
    CHECK(next_gear_rpm < config.cruise_economy_min_rpm);

    // Strong acceleration is not permission to lug the engine: the next
    // ratio must still land at or above the configured cruise floor.
    shifter.update_automatic_shifter(
        input, 5, current_gear_rpm, speed, 0.02f, 0.80f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}


TEST_CASE(shifter_caps_learned_cruise_floor_at_1200_rpm)
{
    Config config;
    config.cruise_economy_min_rpm = 1200.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.learned_upshift_rpm_bias = 75.0f;

    constexpr float speed = 18.1f;
    constexpr float cruise_target = 22.0f;
    const float current_gear_rpm = context.calculate_engine_rpm(5, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(6, speed);
    CHECK(next_gear_rpm >= 1200.0f);
    CHECK(next_gear_rpm < 1275.0f);

    // The truck-specific positive bias must not push the live cruise floor
    // above the learner's documented 1200 RPM upper bound.
    shifter.update_automatic_shifter(
        input, 5, current_gear_rpm, speed, 0.02f, 0.80f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
}


TEST_CASE(shifter_blocks_cruise_economy_upshift_while_materially_below_cruise_target)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    constexpr float speed = 14.0f;
    constexpr float cruise_target = 15.0f;
    const float current_gear_rpm = context.calculate_engine_rpm(4, speed);
    const float next_gear_rpm = context.calculate_engine_rpm(5, speed);
    CHECK(current_gear_rpm > config.cruise_economy_min_rpm);
    CHECK(next_gear_rpm > config.cruise_economy_min_rpm);

    // Both ratios meet the economy floor, but the truck is still 1 m/s below
    // cruise target and should retain its current pull instead of upshifting.
    shifter.update_automatic_shifter(
        input, 4, current_gear_rpm, speed, 0.01f, 0.20f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_blocks_cruise_economy_upshift_during_sustained_speed_loss_until_recovery)
{
    Config config;
    // Isolate the sustained-speed-loss hold from PR #41's separate landing-RPM guard.
    config.cruise_economy_min_rpm = 900.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    constexpr float speed = 15.0f;
    constexpr float cruise_target = 15.0f;
    const float fifth_gear_rpm = context.calculate_engine_rpm(5, speed);
    CHECK(fifth_gear_rpm > config.cruise_economy_min_rpm);

    // Persistent speed loss must prevent a cruise-economy upshift into a
    // ratio the truck is already struggling to hold.
    for (int i = 0; i < 20; ++i)
        shifter.on_speed_sample(
            speed - 0.01f * static_cast<float>(i + 1), -0.01f,
            0.20f, cruise_target, 5, fifth_gear_rpm,
            config, learner, quiet_log);

    shifter.update_automatic_shifter(
        input, 5, fifth_gear_rpm, 14.80f, -0.01f, 0.20f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Flat speed and a very small continued loss are not recovery. The hold
    // must remain active even after substantially more than 18 update units.
    for (int i = 0; i < 20; ++i)
        shifter.on_speed_sample(
            14.80f - 0.001f * static_cast<float>(i + 1), -0.001f,
            0.20f, cruise_target, 5, fifth_gear_rpm,
            config, learner, quiet_log);

    shifter.update_automatic_shifter(
        input, 5, fifth_gear_rpm, 14.78f, -0.001f, 0.20f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Reopen only after sustained positive speed trend has accumulated at
    // least 0.15 m/s of real road-speed gain.
    float recovered_speed = 14.78f;
    for (int i = 0; i < 20; ++i)
    {
        recovered_speed += 0.01f;
        shifter.on_speed_sample(
            recovered_speed, 0.01f, 0.20f, cruise_target, 5,
            fifth_gear_rpm, config, learner, quiet_log);
    }

    shifter.update_automatic_shifter(
        input, 5, fifth_gear_rpm, recovered_speed, 0.01f, 0.20f, 0.0f,
        true, cruise_target, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
}

TEST_CASE(shifter_blocks_cruise_gear_after_delayed_sustained_load_downshift)
{
    Config config;
    config.adaptive_learning_enabled = false;
    config.load_downshift_rpm = 1000.0f;
    config.cruise_economy_min_rpm = 900.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    constexpr float cruise_speed = 15.0f;
    const float fifth_rpm = context.calculate_engine_rpm(5, cruise_speed);
    CHECK(fifth_rpm > config.cruise_economy_min_rpm);

    // Begin with an ordinary successful 5 -> 6 cruise-economy upshift.
    shifter.update_automatic_shifter(
        input, 5, fifth_rpm, cruise_speed, 0.0f, 0.80f, 0.0f,
        true, cruise_speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(shifter.requested_gear(), 6);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 6, 5, 6, config, coasting, learner, tracker, quiet_log);

    // Let the 25-update post-shift cooldown expire. A later load downshift
    // occurs at a small normalized delta but a meaningful cumulative loss.
    shifter.on_rpm_tick(40.0f);
    shifter.on_speed_sample(
        14.80f, -0.0033f, 0.80f, cruise_speed, 6, 900.0f,
        config, learner, quiet_log, 60.0f, context.rpm_limit, context);
    shifter.update_automatic_shifter(
        input, 6, 900.0f, 14.80f, -0.0033f, 0.80f, 0.0f,
        true, cruise_speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::load_downshift);
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log);

    // The ordinary 90-update load hold expires, but the gear that was just
    // rejected remains blocked for the longer failed-ratio retry interval.
    shifter.on_rpm_tick(120.0f);
    shifter.update_automatic_shifter(
        input, 5, context.calculate_engine_rpm(5, cruise_speed),
        14.94f, 0.0f, 0.80f, 0.0f,
        true, cruise_speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_load_downshift_blocks_cruise_economy_upshift_until_holdoff_expires)
{
    Config config;
    // Keep the next ratio above the economy floor so this tests the load holdoff only.
    config.cruise_economy_min_rpm = 900.0f;
    config.load_downshift_rpm = 1100.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    constexpr float speed = 15.0f;
    const float sixth_gear_rpm = context.calculate_engine_rpm(6, speed);

    // Reproduce sustained high-load, low-RPM conditions and let the shifter
    // initiate its normal load downshift from sixth to fifth.
    for (int i = 0; i < 12; ++i)
    {
        shifter.on_speed_sample(
            speed, 0.0f, 0.8f, 0.0f, 6, sixth_gear_rpm,
            config, learner, quiet_log);
    }

    shifter.update_automatic_shifter(
        input, 6, sixth_gear_rpm, speed, 0.0f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::load_downshift);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // Confirm the downshift, then let its cooldown and post-shift grace
    // expire while the longer 180-update upshift block remains active.
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    for (int i = 0; i < 40; ++i)
        shifter.on_rpm_tick();

    const float fifth_gear_rpm = context.calculate_engine_rpm(5, speed);
    shifter.update_automatic_shifter(
        input, 5, fifth_gear_rpm, speed, 0.0f, 0.2f, 0.0f,
        true, speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Once the complete load-downshift holdoff expires, cruise economy may
    // select the taller gear if its landing RPM remains safe.
    for (int i = 0; i < 140; ++i)
        shifter.on_rpm_tick();

    shifter.update_automatic_shifter(
        input, 5, fifth_gear_rpm, speed, 0.0f, 0.2f, 0.0f,
        true, speed, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
}


TEST_CASE(cruise_sustained_load_downshift_uses_cumulative_speed_loss)
{
    Config config;
    config.load_downshift_rpm = 900.0f;
    config.hillclimb_rpm_threshold = 1100.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();

    // A climb can bleed speed gradually. The early response now requires
    // thirty stable samples and at least 0.60 m/s cumulative loss. A small
    // temporary rebound must not erase that accumulated loss.
    for (int i = 1; i <= 30; ++i)
    {
        const float speed = 20.0f - 0.025f * static_cast<float>(i);
        shifter.on_speed_sample(
            speed, -0.025f, 0.80f, 20.0f, 6, 1000.0f,
            config, learner, quiet_log);
    }

    shifter.on_speed_sample(
        19.27f, 0.02f, 0.80f, 20.0f, 6, 1000.0f,
        config, learner, quiet_log);

    shifter.update_automatic_shifter(
        input, 6, 1000.0f, 19.27f, 0.02f, 0.80f, 0.0f,
        true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::load_downshift);

    // The protective downshift must also arm the existing upshift holdoff.
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    for (int i = 0; i < 40; ++i)
        shifter.on_rpm_tick();

    const float fifth_gear_rpm = context.calculate_engine_rpm(5, 19.82f);
    shifter.update_automatic_shifter(
        input, 5, fifth_gear_rpm, 19.82f, 0.0f, 0.20f, 0.0f,
        true, 20.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(shifter_load_downshift_history_clears_after_accumulated_realistic_speed_recovery)
{
    Config config;
    config.adaptive_learning_enabled = false;
    config.load_downshift_rpm = 1000.0f;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    float speed = 20.0f;
    for (int i = 0; i < 12; ++i)
    {
        speed -= 0.01f;
        shifter.on_speed_sample(
            speed, -0.005f, 0.80f, 0.0f, 6, 950.0f,
            config, learner, quiet_log, 2.0f);
    }

    // The truck recovers only 0.01 m/s per update-equivalent. Six such
    // samples make 0.06 m/s total; the old unit-mismatched check never saw
    // this as a meaningful recovery.
    for (int i = 0; i < 6; ++i)
    {
        speed += 0.01f;
        shifter.on_speed_sample(
            speed, 0.005f, 0.80f, 0.0f, 6, 950.0f,
            config, learner, quiet_log, 2.0f);
    }

    // Five new falling-speed samples are not enough to trigger a fresh
    // downshift after the old load history has been cleared.
    for (int i = 0; i < 5; ++i)
    {
        speed -= 0.01f;
        shifter.on_speed_sample(
            speed, -0.005f, 0.80f, 0.0f, 6, 950.0f,
            config, learner, quiet_log, 2.0f);
    }

    shifter.update_automatic_shifter(
        input, 6, 950.0f, speed, -0.01f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}


TEST_CASE(shifter_hillclimb_downshift_setting_can_disable_hillclimb_shift)
{
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;
    auto prepare_hillclimb = [&](Shifter& shifter, Config& config,
                                 AdaptiveLearner& learner) {
        // Thirty steady samples establish the delayed early response.
        // RPM is above the ordinary load threshold, so this isolates the
        // optional higher-RPM hill response after sustained speed loss.
        for (int i = 0; i < 30; ++i)
        {
            const float speed = 20.0f - 0.025f * static_cast<float>(i);
            shifter.on_speed_sample(
                speed, -0.025f, 0.80f, 0.0f, 6, 1000.0f,
                config, learner, quiet_log);
        }
    };

    Config disabled_config;
    disabled_config.hillclimb_downshift_enabled = false;
    Shifter disabled_shifter;
    InputDevice disabled_input;
    CoastingController disabled_coasting;
    AdaptiveLearner disabled_learner;
    prepare_hillclimb(disabled_shifter, disabled_config, disabled_learner);

    disabled_shifter.update_automatic_shifter(
        disabled_input, 6, 1000.0f, 19.275f, -0.025f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        disabled_config, disabled_coasting, disabled_learner,
        quiet_log, context);

    CHECK(!disabled_shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(disabled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    Config enabled_config;
    enabled_config.hillclimb_downshift_enabled = true;
    Shifter enabled_shifter;
    InputDevice enabled_input;
    CoastingController enabled_coasting;
    AdaptiveLearner enabled_learner;
    prepare_hillclimb(enabled_shifter, enabled_config, enabled_learner);

    enabled_shifter.update_automatic_shifter(
        enabled_input, 6, 1000.0f, 19.275f, -0.025f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        enabled_config, enabled_coasting, enabled_learner,
        quiet_log, context);

    CHECK(enabled_shifter.is_shift_in_progress());
    CHECK_EQ(enabled_shifter.requested_gear(), 5);
    CHECK_EQ(enabled_shifter.shift_purpose(), ShiftPurpose::load_downshift);
    CHECK_EQ(
        poll_input(enabled_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
}


TEST_CASE(shifter_corrects_stopped_high_gear_one_acknowledged_step_at_a_time)
{
    Config config; config.takeoff_gear = 2;
    Shifter shifter; InputDevice input; CoastingController coasting;
    AdaptiveLearner learner; TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    const auto update = [&](int gear, float elapsed)
    {
        shifter.update_automatic_shifter(input, gear, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6, config, coasting, learner, quiet_log,
            context, elapsed, -1.0f, 2);
    };
    const auto ack = [&](int from, int to)
    {
        shifter.on_gear_update(input, to, from, 6, config, coasting, learner, tracker,
            quiet_log, 1.0f, 0.0f, context);
    };
    scs_input_event_t event{};

    update(5, 6.0f);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::automatic);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u); CHECK(event.value_bool.value != 0);

    update(5, 1.0f);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u); CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);

    ack(5, 4); update(4, 1.0f);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 3);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u); CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    ack(4, 3); update(3, 1.0f);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u); CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    ack(3, 2); update(2, 1.0f);
    CHECK(!shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    CHECK_EQ(tracker.metrics().automatic_downshifts, 3u);
}

TEST_CASE(shifter_post_neutral_stop_uses_session_startup_gear_not_configured_takeoff)
{
    Config config;
    config.takeoff_gear = 2;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();

    const auto update = [&](int gear)
    {
        shifter.update_automatic_shifter(
            input, gear, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 2, false, 6, config, coasting,
            learner, quiet_log, context, 6.0f, -1.0f, 3);
    };

    // A later Neutral stop must still use the third-gear launch preference
    // captured before startup, even though takeoff_gear is configured as 2.
    update(0);
    CHECK(!shifter.is_shift_in_progress());
    update(5);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::automatic);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);

    // Continue one acknowledged step at a time until the session launch gear
    // (3rd) is reached; configured takeoff gear (2nd) must not be used.
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 0.0f, context);
    update(4);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 3);
}

TEST_CASE(shifter_waits_for_stable_standstill_and_rearms_after_moving_away)
{
    Config config; config.takeoff_gear = 2;
    Shifter shifter; InputDevice input; CoastingController coasting;
    AdaptiveLearner learner; TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};
    const auto update = [&](int gear, float speed, float elapsed)
    {
        shifter.update_automatic_shifter(input, gear, 900.0f, speed, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6, config, coasting, learner, quiet_log,
            context, elapsed, -1.0f, 2);
    };
    update(5, 0.51f, 30.0f); update(5, 0.60f, 30.0f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);

    update(5, 0.50f, 5.0f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    update(5, 0.50f, 1.0f);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(input, 4, 5, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 0.50f, context);
    update(4, 0.51f, 30.0f); update(4, 0.50f, 5.0f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    update(4, 0.50f, 1.0f);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 3);
}

TEST_CASE(shifter_preserves_current_gear_when_no_session_launch_selection_was_captured)
{
    Config config;
    config.takeoff_gear = 2;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    scs_input_event_t event{};

    // No engine-off forward gear was observed. Do not guess from takeoff_gear
    // or minimum_gear; preserve the current game-selected fourth gear.
    shifter.update_automatic_shifter(
        input, 4, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 2, false, 6, config, coasting,
        learner, quiet_log, standard_powertrain(),
        6.0f, -1.0f, 0);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_standstill_neutral_stop_uses_session_launch_selection)
{
    Config config;
    config.takeoff_gear = 2;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    const auto update = [&](int gear, float speed)
    {
        shifter.update_automatic_shifter(
            input, gear, 900.0f, speed, 0.0f, 0.0f, 1.0f,
            false, 0.0f, false, 2, false, 6, config, coasting,
            learner, quiet_log, context, 6.0f, 0.0f, 4);
    };
    const auto acknowledge = [&](int from, int to, float speed)
    {
        shifter.on_gear_update(
            input, to, from, 6, config, coasting, learner, tracker,
            quiet_log, 1.0f, speed, context);
    };
    const auto expect_down_pulse = [&](int from, int to)
    {
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u);
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u);
        CHECK_EQ(event.value_bool.value, 0);
        acknowledge(from, to, 0.8f);
    };

    // ETS2 reports Neutral at a later stop. Keep the session's fourth-gear
    // launch choice rather than falling back to configured takeoff gear 2.
    update(0, 0.20f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The game selects fifth after the truck has started creeping. The
    // physical clutch pedal is released even though effective clutch is 1.0.
    update(5, 0.71f);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    expect_down_pulse(5, 4);

    update(4, 0.80f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_standstill_launch_grace_expires_once_vehicle_moves_away)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    shifter.update_automatic_shifter(
        input, 0, 900.0f, 0.20f, 0.0f, 0.0f, 1.0f,
        false, 0.0f, false, 1, false, 6, config, coasting,
        learner, quiet_log, context, 6.0f, 0.0f, 2);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Above the bounded post-stop crawl window, the latch expires and normal
    // Sequential-mode gear choice is respected again.
    shifter.update_automatic_shifter(
        input, 5, 900.0f, 2.01f, 0.0f, 0.0f, 1.0f,
        false, 0.0f, false, 1, false, 6, config, coasting,
        learner, quiet_log, context, 6.0f, 0.0f, 2);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_standstill_takeoff_respects_clutch_and_existing_shift_interlocks)
{
    Config config; config.takeoff_gear = 2;
    Shifter shifter; InputDevice input; CoastingController coasting; AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};
    const auto update = [&](float effective_clutch, float driver_clutch_input = -1.0f)
    {
        shifter.update_automatic_shifter(
            input, 5, 900.0f, 0.0f, 0.0f, 0.8f, effective_clutch,
            false, 0.0f, true, 5, true, 6, config, coasting, learner,
            quiet_log, context, 6.0f, driver_clutch_input, 2);
    };
    // If player-input telemetry is unavailable, the effective clutch remains
    // the conservative fallback and suppresses correction.
    update(0.5f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    // A pressed player pedal still blocks correction even when ETS2 reports
    // that its effective clutch has been disengaged automatically.
    update(1.0f, 0.5f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    // Effective clutch 1.00 with player clutch input 0.00 is not a pedal press.
    update(1.0f, 0.0f);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
}

TEST_CASE(shifter_does_not_override_stop_gear_when_no_startup_selection_was_captured)
{
    Config config;
    config.takeoff_gear = 1;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    // With no valid engine-off gear sample, do not guess first gear from the
    // config. Preserve the gear the game currently reports.
    shifter.update_automatic_shifter(
        input, 3, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context, 6.0f, -1.0f, 0);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_standstill_takeoff_uses_game_selected_start_gear_one_acknowledged_step_at_a_time)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    const auto update = [&](int gear)
    {
        shifter.update_automatic_shifter(
            input, gear, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6, config, coasting,
            learner, quiet_log, context, 6.0f, -1.0f, 3);
    };
    const auto acknowledge = [&](int from, int to)
    {
        shifter.on_gear_update(
            input, to, from, 6, config, coasting, learner, tracker,
            quiet_log, 1.0f, 0.0f, context);
    };
    const auto expect_up_pulse = [&]()
    {
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK(event.value_bool.value != 0);
        update(shifter.requested_gear() - 1);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);
    };

    update(1);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    expect_up_pulse();
    acknowledge(1, 2);

    update(2);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 3);
    expect_up_pulse();
    acknowledge(2, 3);

    update(3);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
}

TEST_CASE(shifter_honors_engine_off_launch_gear_through_initial_low_speed_crawl)
{
    Config config;
    Shifter shifter;
    shifter.begin_startup_launch_selection();
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    const auto update = [&](int gear, float speed)
    {
        shifter.update_automatic_shifter(
            input, gear, 900.0f, speed, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6, config, coasting,
            learner, quiet_log, context, 6.0f, -1.0f, 3);
    };
    const auto acknowledge = [&](int from, int to, float speed)
    {
        shifter.on_gear_update(
            input, to, from, 6, config, coasting, learner, tracker,
            quiet_log, 1.0f, speed, context);
    };
    const auto expect_up_pulse = [&](int current_gear, float speed)
    {
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK(event.value_bool.value != 0);

        update(current_gear, speed);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);
    };

    // The engine-off selection was third, but the game briefly reports first
    // while the truck is already creeping. EcoDrive must still work toward 3rd.
    update(1, 0.8f);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    expect_up_pulse(1, 0.8f);
    acknowledge(1, 2, 0.8f);

    update(2, 0.9f);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 3);
    expect_up_pulse(2, 0.9f);
    acknowledge(2, 3, 0.9f);

    update(3, 1.0f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_does_not_override_managed_neutral_coast_recovery_with_session_launch_gear)
{
    Config config;
    config.cruise_sailing_resume_cruise_after_demand = false;
    InputDevice input;
    CoastingController coasting;
    Shifter shifter;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 6, 23.5f, 1300.0f, 22.0f, config, quiet_log));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK(coasting.is_cruise_sailing());

    // The managed sailing restore chooses a ratio-safe cruising gear.
    coasting.start_restore_if_needed(
        input, 0, 23.5f, 0.20f, false, true, false,
        1, 6, config, quiet_log, context, true, false,
        "session launch separation test");
    const int cruise_recovery_gear = coasting.restore_target_gear();
    CHECK(cruise_recovery_gear >= 1);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, cruise_recovery_gear, 6, 23.5f,
        config, quiet_log);
    CHECK(coasting.is_post_neutral_recovery());
    CHECK(coasting.is_cruise_sailing_recovery());

    // Even if speed has fallen into the standstill band, the speed-matched
    // Neutral-coasting recovery owns this launch; the fixed session gear 3
    // must not replace its restored gear.
    const float low_speed = 0.20f;
    const float low_speed_rpm =
        context.calculate_engine_rpm(cruise_recovery_gear, low_speed);
    shifter.update_automatic_shifter(
        input, cruise_recovery_gear, low_speed_rpm, low_speed,
        0.0f, 0.0f, 0.0f, false, 0.0f, false, 2, false, 6,
        config, coasting, learner, quiet_log, context,
        6.0f, -1.0f, 3);

    CHECK(!shifter.is_shift_in_progress());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_standstill_takeoff_does_not_override_neutral_reverse_or_pending_shift)
{
    Config config; config.takeoff_gear = 2;
    Shifter shifter; InputDevice input; CoastingController coasting; AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};
    const auto update = [&](int gear)
    {
        shifter.update_automatic_shifter(input, gear, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6, config, coasting, learner,
            quiet_log, context, 6.0f, -1.0f, 2);
    };
    update(0); update(-1);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    shifter.set_shift_in_progress(true); shifter.set_requested_gear(4);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    update(5);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
}

TEST_CASE(shifter_standstill_takeoff_waits_until_protected_recovery_ends)
{
    Config config; config.takeoff_gear = 2;
    Shifter shifter; InputDevice input; CoastingController coasting; AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};
    coasting.set_restore_in_progress(true);
    shifter.update_automatic_shifter(input, 5, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6, config, coasting, learner,
        quiet_log, context, 6.0f, -1.0f, 2);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
    coasting.set_restore_in_progress(false);
    shifter.update_automatic_shifter(input, 5, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6, config, coasting, learner,
        quiet_log, context, 6.0f, -1.0f, 2);
    CHECK(shifter.is_shift_in_progress()); CHECK_EQ(shifter.requested_gear(), 4);
}

TEST_CASE(shifter_standstill_takeoff_yields_during_automatic_gearbox_handoff)
{
    Config config; config.takeoff_gear = 2;
    Shifter shifter; InputDevice input; CoastingController coasting; AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};
    CHECK(coasting.start_cruise_sailing(input, 12, 21.5f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(input, ShiftPurpose::neutralize, 0, 12, config, quiet_log);
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u); CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u); CHECK_EQ(event.value_bool.value, 0);
    shifter.update_automatic_shifter(input, 5, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6, config, coasting, learner, quiet_log, context, 60.0f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_not_found);
}

TEST_CASE(minimum_gear_enforcement_waits_until_driver_releases_clutch)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    // The takeoff-gear floor must not send a gear command while the driver
    // has the clutch pedal pressed. It may enforce the floor after release.
    shifter.update_automatic_shifter(
        input, 1, 900.0f, 5.0f, 0.0f, 0.5f, 0.5f,
        false, 0.0f, true, 3, true, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    shifter.update_automatic_shifter(
        input, 1, 900.0f, 5.0f, 0.0f, 0.5f, 0.0f,
        false, 0.0f, true, 3, true, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(shifter_requests_general_low_rpm_downshift_after_stable_samples)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    for (int i = 0; i < 4; ++i)
    {
        shifter.on_speed_sample(
            20.0f, 0.0f, 0.2f, 0.0f, 6, 850.0f,
            config, learner, quiet_log);
    }

    shifter.update_automatic_shifter(
        input, 6, 850.0f, 20.0f, 0.0f, 0.2f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::automatic);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 1);
}

TEST_CASE(shifter_brake_debounce_uses_fractional_elapsed_updates)
{
    Config config;
    Shifter shifter;

    shifter.on_brake_sample(0.5f, config, 1.25f);
    shifter.on_brake_sample(0.5f, config, 1.25f);
    CHECK(!shifter.is_brake_active());

    shifter.on_brake_sample(0.5f, config, 0.5f);
    CHECK(shifter.is_brake_active());
}

TEST_CASE(shifter_requests_brake_downshift_after_brake_debounce)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    CHECK(shifter.is_brake_active());
    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
}

TEST_CASE(shifter_brake_downshift_does_not_wait_for_long_post_confirmation_cooldown)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    // At 20 m/s the hard RPM ceiling allows 6 -> 5 only.
    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);

    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // At 18 m/s gear 4 is now below the hard ceiling and in the stronger
    // braking band. Do not insert a long cooldown after the prior ack.
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 18.0f, context);
    shifter.update_automatic_shifter(
        input, 5, 1600.0f, 18.0f, -0.5f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(shifter_braking_prefers_lowest_ratio_safe_gear_over_economy_landing_floor)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    // At 10 m/s, gear 2 is the first ratio in the stronger braking band
    // below the 2,150 RPM safety ceiling; gear 1 would exceed that ceiling.
    shifter.update_automatic_shifter(
        input, 6, 500.0f, 10.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    CHECK(input.gear_burst_active());
}

TEST_CASE(shifter_brake_target_uses_1550_rpm_band_and_current_speed_1650_rpm_ceiling)
{
    Config config;
    config.brake_downshift_threshold = 0.15f;
    const auto make_cascadia_context = []
    {
        PowertrainContext context = standard_powertrain();
        context.rpm_limit = 1800.0f;
        context.differential_ratio = 3.55f;
        context.wheel_radius = 0.51f;
        context.forward_ratios = {
            11.52f, 8.51f, 6.05f, 4.38f, 3.20f, 2.29f, 1.95f,
            1.62f, 1.38f, 1.17f, 1.00f, 0.86f, 0.73f
        };
        return context;
    };

    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        const PowertrainContext context = make_cascadia_context();
        for (int i = 0; i < 3; ++i)
            shifter.on_brake_sample(0.8f, config);

        // At the log's 17.90 m/s sample, gear 9 is about 1,642 RPM.
        // Gear 8 is above the 1,650 RPM hard ceiling, so the target must be 9.
        shifter.update_automatic_shifter(
            input, 12, 971.0f, 17.90f, -0.02f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 13,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 1, 0.0f, true);
        CHECK(shifter.is_shift_in_progress());
        CHECK_EQ(shifter.requested_gear(), 9);
        CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
        CHECK(input.gear_burst_active());
        CHECK_EQ(input.gear_burst_steps_remaining(), 3u);
    }

    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        const PowertrainContext context = make_cascadia_context();
        for (int i = 0; i < 3; ++i)
            shifter.on_brake_sample(0.8f, config);

        // At 12.39 m/s, gear 7 is about 1,618 RPM while gear 6 is above
        // 1,650 RPM. Recompute from this current speed, not an extrapolated
        // future speed based on braking deceleration.
        shifter.update_automatic_shifter(
            input, 10, 971.0f, 12.39f, -0.08f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 13,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 1, 0.0f, true);
        CHECK(shifter.is_shift_in_progress());
        CHECK_EQ(shifter.requested_gear(), 7);
        CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
        CHECK(input.gear_burst_active());
        CHECK_EQ(input.gear_burst_steps_remaining(), 3u);
    }
}

TEST_CASE(shifter_braking_downshifts_into_crawl_using_pedal_throttle_not_cruise_demand)
{
    Config config;
    config.downshift_rpm = 900.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.differential_ratio = 3.55f;
    context.wheel_radius = 0.51f;
    context.forward_ratios = {
        11.52f, 8.51f, 6.05f, 4.38f, 3.20f, 2.29f, 1.95f,
        1.62f, 1.38f, 1.17f, 1.00f, 0.86f, 0.73f
    };

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);
    CHECK(shifter.is_brake_active());

    constexpr float speed = 1.5f;
    const float landing_gear_3 = context.calculate_engine_rpm(3, speed);
    const float landing_gear_2 = context.calculate_engine_rpm(2, speed);
    CHECK(landing_gear_3 < 800.0f);
    CHECK(landing_gear_2 >= 800.0f);

    // Simulated throttle can still contain cruise demand while the physical
    // accelerator pedal is released. Service-brake logic must use the pedal.
    shifter.update_automatic_shifter(
        input, 7, context.calculate_engine_rpm(7, speed), speed,
        0.0f, 0.35f, 0.0f,
        false, 0.0f, false, 1, false, 13,
        config, coasting, learner, quiet_log, context,
        1.0f, -1.0f, 0, 0.0f, true);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 3); // Four-step burst cap from 7th.
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    CHECK(input.gear_burst_active());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // First event claims the clutch.
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(shifter_braking_to_stop_latch_survives_brake_release_and_reaches_selected_launch_gear)
{
    Config config;
    config.brake_downshift_enabled = false; // isolate the post-stop latch
    config.brake_downshift_threshold = 0.15f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    const auto update = [&](int gear, float speed)
    {
        shifter.update_automatic_shifter(
            input, gear, 900.0f, speed, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 16,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 2, 0.0f, true);
    };
    const auto acknowledge = [&](int from, int to)
    {
        shifter.on_gear_update(
            input, to, from, 6, config, coasting, learner, tracker,
            quiet_log, 1.0f, 0.0f, context);
    };
    const auto expect_downshift = [&](int from, int to)
    {
        CHECK(shifter.is_shift_in_progress());
        CHECK_EQ(shifter.requested_gear(), to);
        CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::automatic);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u);
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u);
        CHECK_EQ(event.value_bool.value, 0);
        acknowledge(from, to);
    };

    // Model a real braking event: establish the brake debounce, decelerate
    // through the moving-speed range, reach a confirmed stop, then release.
    // 0.6 is below the configured service-brake activation threshold.
    for (int i = 0; i < 60; ++i)
        shifter.on_brake_sample(0.8f, config, 1.0f);
    for (const float speed : {8.0f, 4.0f, 1.0f, 0.2f})
    {
        // Brake telemetry is sampled continuously by the game, not just once
        // when the pedal is first pressed.
        shifter.on_brake_sample(0.8f, config, 1.0f);
        shifter.update_automatic_shifter(
            input, 7, 1200.0f, speed, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 16,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 2, 0.0f, true);
    }
    CHECK(!shifter.is_shift_in_progress());
    shifter.on_brake_sample(0.0f, config, 1.0f);

    for (int i = 0; i < 6; ++i)
        update(7, 0.0f);
    expect_downshift(7, 6);

    update(6, 0.0f);
    expect_downshift(6, 5);
    update(5, 0.0f);
    expect_downshift(5, 4);
    update(4, 0.0f);
    expect_downshift(4, 3);
    update(3, 0.0f);
    expect_downshift(3, 2);

    // Once the selected launch gear is confirmed, it remains there while
    // waiting; no extra shift pulse is generated without driver input.
    update(2, 0.0f);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_recovers_low_speed_neutral_after_brake_downshift_timeout_without_throttle)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    Config config;
    config.takeoff_gear = 1; // The live selected launch gear must take precedence.
    Shifter shifter;
    InputDevice input;
    input.set_time_source(clock);
    shifter.set_time_source(clock);
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    // One continuous second of braking latches the selected 2nd launch gear.
    for (int i = 0; i < 60; ++i)
        shifter.on_brake_sample(0.8f, config, 1.0f);

    // From 6th at 10 m/s the safe target is 2nd: four pulses are sent with
    // clutch ownership and the ordinary short inter-pulse gap.
    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 10.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 2, 0.0f, true);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    CHECK(input.gear_burst_active());

    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS

    for (int pulse = 0; pulse < 4; ++pulse)
    {
        clock->advance(std::chrono::milliseconds(25));
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u); // geardown PRESS
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u); // geardown RELEASE
        CHECK_EQ(event.value_bool.value, 0);
    }
    CHECK(input.gear_burst_pulses_complete());

    // A Neutral readback while still rolling is not treated as standstill.
    shifter.on_gear_update(
        input, 0, 6, 6, config, coasting, learner, tracker,
        quiet_log, 119.0f, 12.0f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);

    // ATS is still reporting Neutral when speed reaches the observed 0.68 m/s.
    // Hand off to protected launch recovery instead of stranding the burst.
    shifter.on_gear_update(
        input, 0, 0, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 0.68f, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!input.gear_burst_active());

    // Brake release must not discard the one-second request.
    shifter.on_brake_sample(0.0f, config, 1.0f);
    const auto update_neutral = [&](float speed, float effective_throttle)
    {
        shifter.update_automatic_shifter(
            input, 0, 549.0f, speed, 0.0f, effective_throttle, 0.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 2, 0.0f, true);
    };

    // Residual simulated torque at 12 m/s must not trigger a takeoff-gear
    // restore or bypass the low-speed gate.
    update_neutral(12.0f, 0.13f);
    CHECK(!coasting.is_restore_in_progress());

    // At 0.68 m/s, protected recovery starts without throttle and prefers the
    // live selected 2nd gear over config.takeoff_gear=1.
    update_neutral(0.68f, 0.13f);
    CHECK(coasting.is_restore_in_progress());
    CHECK_EQ(coasting.restore_target_gear(), 2);
    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(shifter_brake_tap_while_continuing_to_drive_does_not_latch_a_stop)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    shifter.on_brake_sample(0.6f, config, 3.0f);
    shifter.update_automatic_shifter(
        input, 7, 1200.0f, 12.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        3.0f, 0.0f, 2, 0.0f, true);
    shifter.on_brake_sample(0.0f, config, 1.0f);

    // Releasing the brake while still moving cancels the pending stop intent.
    shifter.update_automatic_shifter(
        input, 7, 1200.0f, 8.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        6.0f, 0.0f, 2, 0.0f, true);
    for (int i = 0; i < 8; ++i)
        shifter.update_automatic_shifter(
            input, 7, 900.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            6.0f, 0.0f, 2, 0.0f, true);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_requests_retarder_downshift_when_engine_brake_is_active)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.retarder_level = 2;

    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::retarder_downshift);
}

TEST_CASE(shifter_speed_limit_toggle_controls_upshift_hold)
{
    Config config;
    config.speed_limit_awareness_enabled = true;
    Shifter limited_shifter;
    InputDevice limited_input;
    CoastingController limited_coasting;
    AdaptiveLearner limited_learner;
    PowertrainContext context = standard_powertrain();
    context.speed_limit_mps = 8.0f;

    limited_shifter.update_automatic_shifter(
        limited_input, 4, 1500.0f, 11.0f, 0.0f, 0.5f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, limited_coasting, limited_learner, quiet_log, context);
    CHECK(!limited_shifter.is_shift_in_progress());

    config.speed_limit_awareness_enabled = false;
    Shifter unrestricted_shifter;
    InputDevice unrestricted_input;
    CoastingController unrestricted_coasting;
    AdaptiveLearner unrestricted_learner;

    unrestricted_shifter.update_automatic_shifter(
        unrestricted_input, 4, 1500.0f, 11.0f, 0.0f, 0.5f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, unrestricted_coasting, unrestricted_learner, quiet_log, context);
    CHECK(unrestricted_shifter.is_shift_in_progress());
    CHECK_EQ(unrestricted_shifter.requested_gear(), 5);
}

TEST_CASE(shifter_multi_upshift_waits_for_the_ratio_derived_trigger_and_clutch_settle)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    const auto clock = std::make_shared<ManualTimeSource>();
    Shifter shifter;
    InputDevice input;
    input.set_time_source(clock);
    shifter.set_time_source(clock);
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    // The ordinary threshold has been crossed, but the ratio-derived burst
    // trigger has not. Do not send an adjacent shift pulse or engage clutch.
    shifter.update_automatic_shifter(
        input, 3, 1500.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    shifter.update_automatic_shifter(
        input, 3, 1650.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.gear_burst_steps_remaining(), 2u);

    // Clutch press is the first SCS event. The gear-up pulse cannot precede
    // the 25 ms settle period measured from that emitted edge.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);
    clock->advance(std::chrono::milliseconds(24));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found);
    clock->advance(std::chrono::milliseconds(1));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(input.gear_burst_emitted_press_count(), 1u);
}

TEST_CASE(shifter_allows_three_pulse_bursts_from_low_gears_at_925_rpm_landing)
{
    const auto burst_target = [](int start_gear, int target_gear, float landing_rpm)
    {
        Config config;
        config.multi_upshift_enabled = true;
        config.multi_upshift_max_gear = 6;
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        PowertrainContext context;
        context.differential_ratio = 2.73f;
        context.wheel_radius = 0.51f;
        context.rpm_limit = 2300.0f;
        context.cargo_mass_kg = 20991.0f;
        context.forward_ratios = {
            14.930f, 11.638f, 9.024f, 7.035f, 5.644f, 4.400f
        };

        constexpr float TWO_PI = 6.2831853f;
        const float speed = landing_rpm * context.wheel_radius * TWO_PI /
            (60.0f * context.get_ratio(target_gear) * context.differential_ratio);
        const float source_rpm = context.calculate_engine_rpm(start_gear, speed);
        shifter.update_automatic_shifter(
            input, start_gear, source_rpm, speed, 0.10f, 0.80f, 0.0f,
            false, 0.0f, true, 1, false, 12,
            config, coasting, learner, quiet_log, context);

        return shifter.is_shift_in_progress() &&
               shifter.requested_gear() == target_gear &&
               input.gear_burst_active() &&
               input.gear_burst_steps_remaining() == 3u;
    };

    // These are the exact low-gear candidates rejected by ecodrive16's 950 RPM
    // live landing check: New Actros 2->5 and 3->6.
    CHECK(burst_target(2, 5, 930.0f));
    CHECK(burst_target(3, 6, 930.0f));
}

TEST_CASE(shifter_low_gear_three_pulse_burst_rejects_landing_below_925_rpm)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context;
    context.differential_ratio = 2.73f;
    context.wheel_radius = 0.51f;
    context.rpm_limit = 2300.0f;
    context.forward_ratios = {
        14.930f, 11.638f, 9.024f, 7.035f, 5.644f
    };

    constexpr float TWO_PI = 6.2831853f;
    const float speed = 920.0f * context.wheel_radius * TWO_PI /
        (60.0f * context.get_ratio(5) * context.differential_ratio);
    // Slightly higher measured engine RPM makes the planner validate now;
    // the independent speed-derived target RPM must still enforce the floor.
    shifter.update_automatic_shifter(
        input, 2, 1920.0f, speed, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 12,
        config, coasting, learner, quiet_log, context);

    // Candidate 2->5 is below 925 RPM, so the planner falls back to the
    // independently safe two-pulse 2->4 candidate (landing above 950 RPM).
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.gear_burst_steps_remaining(), 2u);
}

TEST_CASE(shifter_multi_upshift_uses_log_level_throttle_and_caps_the_burst_at_three_steps)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 7;

    const auto clock = std::make_shared<ManualTimeSource>();
    Shifter shifter;
    InputDevice input;
    input.set_time_source(clock);
    shifter.set_time_source(clock);
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios = {
        4.0f, 3.0f, 2.2f, 1.8f, 1.5f, 1.1f, 0.95f
    };
    context.cargo_mass_kg = 20991.0f;

    // Around 50% throttle is sufficient. The planner selects a safe three-step
    // landing, but does not expand beyond the configured destination ceiling.
    shifter.update_automatic_shifter(
        input, 4, 1900.0f, 20.0f, 0.10f, 0.50f, 0.0f,
        false, 0.0f, true, 1, false, 7,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 7);
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.gear_burst_steps_remaining(), 3u);
}

TEST_CASE(shifter_strong_acceleration_keeps_normal_upshift_in_the_economy_band)
{
    Config config;
    config.multi_upshift_enabled = false;
    const PowertrainContext context = standard_powertrain();

    Shifter below_threshold_shifter;
    InputDevice below_threshold_input;
    CoastingController below_threshold_coasting;
    AdaptiveLearner below_threshold_learner;
    below_threshold_shifter.update_automatic_shifter(
        below_threshold_input, 3, 1199.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, below_threshold_coasting, below_threshold_learner,
        quiet_log, context);
    CHECK(!below_threshold_shifter.is_shift_in_progress());

    // Strong throttle is not a reason to add another 150 RPM to a normal shift.
    Shifter at_threshold_shifter;
    InputDevice at_threshold_input;
    CoastingController at_threshold_coasting;
    AdaptiveLearner at_threshold_learner;
    at_threshold_shifter.update_automatic_shifter(
        at_threshold_input, 3, 1201.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, at_threshold_coasting, at_threshold_learner,
        quiet_log, context);
    CHECK(at_threshold_shifter.is_shift_in_progress());
}

TEST_CASE(shifter_high_throttle_upshift_allowance_is_opt_in_and_bounded)
{
    Config config;
    config.multi_upshift_enabled = false;
    config.high_throttle_upshift_enabled = true;
    config.high_throttle_upshift_throttle = 0.70f;
    config.high_throttle_upshift_rpm = 1550.0f;
    const PowertrainContext context = standard_powertrain();

    Shifter below_shifter;
    InputDevice below_input;
    CoastingController below_coasting;
    AdaptiveLearner below_learner;
    below_shifter.update_automatic_shifter(
        below_input, 3, 1500.0f, 15.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, below_coasting, below_learner, quiet_log, context);
    CHECK(!below_shifter.is_shift_in_progress());

    Shifter at_shifter;
    InputDevice at_input;
    CoastingController at_coasting;
    AdaptiveLearner at_learner;
    at_shifter.update_automatic_shifter(
        at_input, 3, 1551.0f, 15.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, at_coasting, at_learner, quiet_log, context);
    CHECK(at_shifter.is_shift_in_progress());
    CHECK_EQ(at_shifter.requested_gear(), 4);
}

TEST_CASE(shifter_skip_upshift_rpm_setting_delays_burst_without_delaying_adjacent_shifts)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 7;
    config.skip_upshift_rpm = 2100.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios = {
        4.0f, 3.0f, 2.2f, 1.8f, 1.5f, 1.1f, 0.95f
    };

    shifter.update_automatic_shifter(
        input, 4, 1900.0f, 20.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 7,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_skip_upshift_respects_cargo_limit_and_falls_back_to_adjacent)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 7;
    config.skip_upshift_max_cargo_kg = 15000.0f;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios = {
        4.0f, 3.0f, 2.2f, 1.8f, 1.5f, 1.1f, 0.95f
    };
    context.cargo_mass_kg = 20991.0f;

    shifter.update_automatic_shifter(
        input, 4, 1900.0f, 20.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 7,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_caps_normal_upshift_threshold_at_1300_rpm)
{
    Config config;
    config.multi_upshift_enabled = false;
    config.upshift_rpm = 1350.0f;
    const PowertrainContext context = standard_powertrain();

    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;

    // Existing configs may still specify 1350 RPM, but normal automatic
    // upshifts must now use the lower 1300 RPM ceiling.
    shifter.update_automatic_shifter(
        input, 3, 1301.0f, 15.0f, 0.10f, 0.20f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
}

TEST_CASE(shifter_blocks_upshift_when_next_gear_landing_is_too_close_to_low_rpm_threshold)
{
    Config config;
    config.multi_upshift_enabled = false;
    config.downshift_rpm = 900.0f;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios = {
        11.52f, 8.55f, 6.28f, 4.67f, 3.30f,
        2.46f, 1.83f, 1.34f, 1.00f, 0.78f
    };

    // The Volvo VNL's 8th -> 9th ratio can land below 950 RPM while the
    // source gear has crossed its 1,200 RPM upshift threshold. Do not select
    // that ratio only to trigger an immediate low-RPM downshift back to 8th.
    const float low_speed = 13.60f;
    const float low_source_rpm = context.calculate_engine_rpm(8, low_speed);
    const float low_landing_rpm = context.calculate_engine_rpm(9, low_speed);
    CHECK(low_source_rpm >= config.upshift_rpm);
    CHECK(low_landing_rpm < 950.0f);

    Shifter blocked_shifter;
    InputDevice blocked_input;
    CoastingController blocked_coasting;
    AdaptiveLearner blocked_learner;
    blocked_shifter.update_automatic_shifter(
        blocked_input, 8, low_source_rpm, low_speed, 0.10f, 0.20f, 0.0f,
        false, 0.0f, true, 1, false, 10,
        config, blocked_coasting, blocked_learner, quiet_log, context);

    CHECK(!blocked_shifter.is_shift_in_progress());
    CHECK_EQ(blocked_shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(blocked_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Once road speed is high enough for the next ratio to land above the
    // guarded floor, the adjacent upshift remains available.
    const float safe_speed = 14.30f;
    const float safe_source_rpm = context.calculate_engine_rpm(8, safe_speed);
    const float safe_landing_rpm = context.calculate_engine_rpm(9, safe_speed);
    CHECK(safe_source_rpm >= config.upshift_rpm);
    CHECK(safe_landing_rpm >= 950.0f);

    Shifter safe_shifter;
    InputDevice safe_input;
    CoastingController safe_coasting;
    AdaptiveLearner safe_learner;
    safe_shifter.update_automatic_shifter(
        safe_input, 8, safe_source_rpm, safe_speed, 0.10f, 0.20f, 0.0f,
        false, 0.0f, true, 1, false, 10,
        config, safe_coasting, safe_learner, quiet_log, context);

    CHECK(safe_shifter.is_shift_in_progress());
    CHECK_EQ(safe_shifter.requested_gear(), 9);
    CHECK_EQ(
        poll_input(safe_input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(shifter_applies_only_bounded_learned_rpm_threshold_adjustments)
{
    Config config;
    config.multi_upshift_enabled = false;
    const PowertrainContext base_context = standard_powertrain();

    PowertrainContext later_context = base_context;
    later_context.learned_upshift_rpm_bias = 75.0f;
    Shifter later_shifter;
    InputDevice later_input;
    CoastingController later_coasting;
    AdaptiveLearner later_learner;
    later_shifter.update_automatic_shifter(
        later_input, 3, 1225.0f, 15.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, later_coasting, later_learner, quiet_log, later_context);
    CHECK(!later_shifter.is_shift_in_progress());

    PowertrainContext earlier_context = base_context;
    earlier_context.learned_upshift_rpm_bias = -75.0f;
    Shifter earlier_shifter;
    InputDevice earlier_input;
    CoastingController earlier_coasting;
    AdaptiveLearner earlier_learner;
    earlier_shifter.update_automatic_shifter(
        earlier_input, 3, 1126.0f, 15.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, earlier_coasting, earlier_learner, quiet_log, earlier_context);
    CHECK(earlier_shifter.is_shift_in_progress());
    CHECK_EQ(earlier_shifter.requested_gear(), 4);

    // Learning cannot exceed the explicit clamps in the shift controller.
    PowertrainContext excessive_context = base_context;
    excessive_context.learned_upshift_rpm_bias = -500.0f;
    Shifter excessive_shifter;
    InputDevice excessive_input;
    CoastingController excessive_coasting;
    AdaptiveLearner excessive_learner;
    excessive_shifter.update_automatic_shifter(
        excessive_input, 3, 1126.0f, 15.0f, 0.10f, 0.80f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, excessive_coasting, excessive_learner, quiet_log, excessive_context);
    CHECK(excessive_shifter.is_shift_in_progress());
    CHECK_EQ(excessive_shifter.requested_gear(), 4);
}

TEST_CASE(shifter_default_multi_upshift_reaches_high_truck_gears)
{
    Config config;
    CHECK_EQ(config.multi_upshift_max_gear, 16);
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios = {
        4.0f, 3.0f, 2.2f, 1.8f, 1.5f, 1.2f, 1.0f, 0.90f,
        0.82f, 0.75f, 0.68f, 0.62f, 0.58f, 0.54f, 0.50f, 0.47f
    };

    shifter.update_automatic_shifter(
        input, 7, 1950.0f, 20.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 16,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK(shifter.requested_gear() > 8);
    CHECK(shifter.requested_gear() <= 10);
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.gear_burst_steps_remaining(), 3u);
}

TEST_CASE(shifter_mild_cruise_speed_loss_does_not_trigger_hill_downshift)
{
    Config config;
    config.adaptive_learning_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 1.0f;
    context.forward_ratios = {
        4.0f, 3.0f, 2.2f, 1.8f, 1.5f, 1.2f, 1.0f, 0.90f,
        0.82f, 0.75f, 0.68f, 0.62f
    };

    for (int i = 1; i <= 60; ++i)
    {
        const float speed = 25.0f - 0.2f * static_cast<float>(i) / 60.0f;
        shifter.on_speed_sample(
            speed, -0.2f / 60.0f, 0.8f, 25.0f, 12, 1050.0f,
            config, learner, quiet_log, 1.0f, 2300.0f, context);
    }

    shifter.update_automatic_shifter(
        input, 12, 1050.0f, 24.8f, -0.0033f, 0.8f, 0.0f,
        true, 25.0f, true, 1, false, 12,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(shifter_multi_upshift_uses_adjacent_shift_when_no_safe_burst_window_exists)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1500.0f;

    // This speed gives an ordinary fourth-gear landing above the minimum,
    // but no ratio-derived skip trigger can fit below the 1,200 RPM safety
    // ceiling (engine limit minus the 300 RPM margin).
    shifter.update_automatic_shifter(
        input, 3, 1300.0f, 9.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_multi_upshift_below_throttle_gate_falls_back_to_one_step)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 7;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios.resize(7, 0.0f);
    context.forward_ratios[5] = 0.9f;
    context.forward_ratios[6] = 0.8f;

    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 20.0f, 0.10f, 0.44f, 0.0f,
        false, 0.0f, true, 1, false, 7,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
}

TEST_CASE(shifter_partial_ratios_allow_one_step_upshift_without_skipping_unknown_gears)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 6;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[3] = 0.0f; // Fourth gear ratio is unavailable.

    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // Incomplete ratio data must not suppress the ordinary one-step shift,
    // nor may it authorize a multi-step jump over the unknown fourth gear.
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_brake_downshift_defers_when_adjacent_ratio_is_missing)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[3] = 0.0f; // Fourth gear ratio is unavailable.

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    shifter.update_automatic_shifter(
        input, 5, 1600.0f, 20.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // Braking must not turn an unknown ratio into an RPM guess. The candidate
    // is deferred until the actual gear ratio is available.
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::none);
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(coasting_multi_step_downshift_rechecks_landing_rpm_after_first_ack)
{
    Config config;
    config.restore_wait_updates = 1;
    CoastingController coasting;
    InputDevice input;
    Shifter shifter;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));
    CHECK_EQ(coasting.coast_target_gear(), 4);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_gear_coasting(
        input, 6, 18.0f, 1200.0f, 1, 6, 0.0f, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates,
        context, 1.0f);
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(requested_gear);
    shifter.set_shift_purpose(purpose);
    shifter.set_multi_shift_active(true, 6);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // At 20 m/s the remaining gear 5 -> 4 downshift exceeds the 2,100 RPM
    // landing ceiling, so the sequence stops after the acknowledged 6 -> 5.
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 20.0f, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!coasting.is_in_gear_coasting());
    CHECK_EQ(coasting.remembered_gear(), 5);
    CHECK_EQ(tracker.metrics().total_shifts, 1u);
    CHECK_EQ(tracker.metrics().automatic_downshifts, 1u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_multi_step_downshift_finishes_safe_target_after_brake_stops_coasting)
{
    Config config;
    config.restore_wait_updates = 1;
    CoastingController coasting;
    InputDevice input;
    Shifter shifter;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));
    CHECK_EQ(coasting.coast_target_gear(), 4);

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_gear_coasting(
        input, 6, 18.0f, 1200.0f, 1, 6, 0.0f, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates,
        context, 1.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 4);
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(requested_gear);
    shifter.set_shift_purpose(purpose);
    shifter.set_multi_shift_active(true, 6);

    // Consume the first adjacent step (6 -> 5).
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // Service braking stops the coasting controller, but must not erase the
    // already-armed, ratio-checked shift transaction.
    coasting.stop_gear_coasting();
    CHECK(!coasting.is_in_gear_coasting());
    CHECK(shifter.is_multi_shift_active());

    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 18.0f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);

    // The next pulse is sent only after the intermediate gear is confirmed.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_partial_ratios_fall_back_only_one_gear_at_a_time)
{
    Config config;
    config.coast_downshift_gears = 2;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[4] = 0.0f; // Fifth gear ratio is unavailable.

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));
    CHECK(coasting.is_in_gear_coasting());

    // Even though fourth gear has a ratio, EcoDrive cannot skip the unknown
    // fifth gear to reach it. It may use only the adjacent one-step estimate.
    CHECK_EQ(coasting.coast_target_gear(), 5);
}

TEST_CASE(coasting_without_ratios_falls_back_to_one_downshift_not_two)
{
    Config config;
    config.coast_downshift_gears = 2;
    CoastingController coasting;

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, PowertrainContext{}, quiet_log));
    CHECK_EQ(coasting.coast_target_gear(), 5);
}

TEST_CASE(shifter_falls_back_to_single_upshift_without_exact_ratios)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;

    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, PowertrainContext{});

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
}

TEST_CASE(shifter_respects_multi_upshift_destination_gear_limit)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 4;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;

    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 15.0f, 0.10f, 0.8f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, standard_powertrain());

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
}

TEST_CASE(shifter_multi_step_upshift_queues_next_pulse_only_after_gear_ack)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    scs_input_event_t event{};

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 3);
    CHECK(input.request_command(InputDevice::Command::gear_up));

    // The first one-step command is consumed and released.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);

    // No second pulse is available until gear 4 is reported by telemetry.
    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
}


TEST_CASE(shifter_multi_step_upshift_completes_when_telemetry_jumps_to_final_gear)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    scs_input_event_t event{};

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 3);
    CHECK(input.request_command(InputDevice::Command::gear_up));

    // The game receives the first one-step pulse.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // SCS can report only the latest gear if two changes happen between
    // telemetry frames. Reaching the final target completes both steps once.
    shifter.on_gear_update(
        input, 5, 3, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_does_not_reverse_a_pending_upshift_burst_when_braking_starts)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    scs_input_event_t event{};

    // Simulate the first upshift of a 5 -> 7 automatic burst being
    // acknowledged. The second gear-up pulse is now waiting in the input queue.
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(7);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 5);
    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 6, 5, 8, config, coasting, learner, tracker, quiet_log);
    CHECK(shifter.is_shift_in_progress());

    // A strong brake request would normally ask for a downshift. It must not
    // replace or reverse the already-running acknowledged upshift sequence.
    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);
    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 10.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 8,
        config, coasting, learner, quiet_log, standard_powertrain());

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 7);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    shifter.on_gear_update(
        input, 7, 6, 8, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_downshifts, 0u);
}

TEST_CASE(shifter_multi_step_brake_downshift_uses_clutch_owned_geardown_burst)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    Config config;
    Shifter shifter;
    InputDevice input;
    input.set_time_source(clock);
    shifter.set_time_source(clock);
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    for (int i = 0; i < 60; ++i)
        shifter.on_brake_sample(0.5f, config, 1.0f);

    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 10.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 2, 0.0f, true);

    // A verified, two-to-four-step braking request owns the clutch and emits
    // geardown pulses as a single transaction rather than waiting one ack per
    // 0.45-second sequential shift.
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    CHECK(input.gear_burst_active());
    CHECK(input.is_clutch_held());
    CHECK_EQ(input.gear_burst_steps_remaining(), 4u);

    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS
    CHECK(event.value_bool.value != 0);

    const auto emit_next_downshift_pulse = [&]()
    {
        clock->advance(std::chrono::milliseconds(25));
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u); // geardown PRESS
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u); // geardown RELEASE
        CHECK_EQ(event.value_bool.value, 0);
    };

    emit_next_downshift_pulse();
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 9.5f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(input.gear_burst_emitted_press_count(), 1u);

    emit_next_downshift_pulse();
    shifter.on_gear_update(
        input, 4, 5, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 9.0f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(input.gear_burst_emitted_press_count(), 2u);

    emit_next_downshift_pulse();
    shifter.on_gear_update(
        input, 3, 4, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 8.5f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK_EQ(input.gear_burst_emitted_press_count(), 3u);

    emit_next_downshift_pulse();
    CHECK(input.gear_burst_pulses_complete());
    CHECK_EQ(input.gear_burst_emitted_press_count(), 4u);

    shifter.on_gear_update(
        input, 2, 3, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 8.0f, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(!input.gear_burst_active());

    // The final gear acknowledgement completes the transaction and releases
    // the clutch, while every emitted geardown PRESS has already been released.
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(input.gear_commands_idle());
}

TEST_CASE(shifter_abandons_brake_shift_if_neutral_readback_persists_beyond_grace)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    Config config;
    Shifter shifter;
    InputDevice input;
    input.set_time_source(clock);
    shifter.set_time_source(clock);
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    std::vector<std::string> messages;

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 10.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK(input.gear_burst_active());

    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS

    // Emit all four downshift pulses but withhold gear telemetry. ATS is still
    // in the two-second Neutral readback grace, so the transaction stays owned.
    for (int pulse = 0; pulse < 4; ++pulse)
    {
        clock->advance(std::chrono::milliseconds(25));
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u);
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u);
        CHECK_EQ(event.value_bool.value, 0);
    }
    CHECK(input.gear_burst_pulses_complete());

    shifter.on_gear_update(
        input, 0, 6, 6, config, coasting, learner, tracker,
        [&messages](const char* message) { messages.emplace_back(message); },
        119.0f, 9.0f, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2);
    CHECK(std::none_of(messages.begin(), messages.end(), [](const std::string& m)
    {
        return m.find("timed out in Neutral") != std::string::npos;
    }));

    shifter.on_gear_update(
        input, 0, 0, 6, config, coasting, learner, tracker,
        [&messages](const char* message) { messages.emplace_back(message); },
        1.0f, 9.0f, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(!input.gear_burst_active());
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& m)
    {
        return m.find("downshift entered transient Neutral wait") != std::string::npos &&
               m.find("speed=") != std::string::npos &&
               m.find("rpm=") != std::string::npos &&
               m.find("brake=") != std::string::npos &&
               m.find("effective_clutch=") != std::string::npos &&
               m.find("pedal_clutch=") != std::string::npos &&
               m.find("elapsed_s=") != std::string::npos;
    }));
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& m)
    {
        return m.find("timed out in Neutral") != std::string::npos &&
               m.find("elapsed_s=") != std::string::npos;
    }));

    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_not_found);
}

TEST_CASE(coasting_restarts_once_after_missing_telemetry_without_duplicate_restore_pulses)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    Shifter shifter;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();

    // Enter cruise sailing in a realistic rolling gear, then confirm neutral.
    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log));
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 0);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    coasting.observe_cruise_state(true);
    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.is_automatic_gearbox_handoff());

    // The Automatic handoff is already active throughout Neutral sailing.
    // Recovery only starts its safe-gear selection timeout; it does not send
    // a second mode toggle.
    coasting.start_restore_if_needed(
        input, 0, 22.0f, 0.0f, true, true, false,
        1, 6, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());

    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 2.0f);
    CHECK(!shift_in_progress);
    CHECK_EQ(requested_gear, 0);
    CHECK_EQ(purpose, ShiftPurpose::none);

    // The mode press is sent once. A fresh telemetry reset must not forget
    // that the game is now assumed to be in Automatic mode.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    coasting.update_restore_logic(
        input, 0, true, 6, config, quiet_log,
        shift_in_progress, requested_gear, purpose, shift_wait_updates, 1.0f);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u);
    CHECK_EQ(event.value_bool.value, 0);

    input.cancel_pending_commands();
    shifter.reset();
    coasting.reset();
    // A telemetry-only reset with the input device still active preserves the
    // whole in-flight mode and Drive selection transaction, not just the flag.
    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.is_restore_in_progress());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!input.is_clutch_held());
    CHECK_NEAR(coasting.remembered_cruise_speed(), 22.0f, 0.001f);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // The first game-selected gear after telemetry resumes is validated and
    // causes exactly one return toggle to Sequential.
    shifter.on_gear_update(
        input, 6, 0, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 22.0f, context);
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(coasting.remembered_gear(), 6);
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    coasting.update_automatic_gearbox_mode(input, config, quiet_log);
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
}


TEST_CASE(coasting_input_api_lifecycle_reset_drops_automatic_mode_assumption)
{
    Config config;
    InputDevice input;
    CoastingController coasting;

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK(coasting.is_automatic_gearbox_handoff());

    // Match scs_input_shutdown(): discard queued semantic inputs, then reset
    // the controller with preserve=false because the device is being removed.
    input.cancel_pending_commands(false, false);
    coasting.reset(false);
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK(!coasting.is_cruise_sailing());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(coasting_reset_clears_post_neutral_recovery_after_engine_stop)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);

    // Exercise engine-stop cleanup after a pedal-requested restore, rather
    // than relying on the removed saved-cruise-speed trigger.
    coasting.start_restore_if_needed(
        input, 0, 20.9f, 0.20f, false, true, false,
        1, 16, config, quiet_log, context);
    CHECK(coasting.is_restore_in_progress());
    CHECK(!input.is_clutch_held());

    const int target = coasting.restore_target_gear();
    CHECK(target > 1);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, target, 16, 20.9f, config, quiet_log);
    CHECK(coasting.is_post_neutral_recovery());

    // Telemetry's engine-stop path first cancels queued inputs (including
    // clutch hold/cruise resume), then resets the coasting state machine.
    input.cancel_pending_commands();
    coasting.reset();

    CHECK(!coasting.is_post_neutral_recovery());
    CHECK(!coasting.is_cruise_sailing());
    CHECK(!coasting.is_restore_in_progress());
    CHECK_EQ(coasting.remembered_cruise_speed(), 0.0f);
    CHECK(!input.is_clutch_held());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_multi_upshift_completes_only_after_final_gear_acknowledgement)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const auto clock = begin_multi_upshift_for_test(
        shifter, input, config, coasting, learner);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK(shifter.last_trace_decision_code() == "shift.accepted.multi_upshift");
    CHECK_EQ(shifter.trace_decision_sequence(), 1u);

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS
    clock->advance(std::chrono::milliseconds(25));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u); // first gear-up PRESS

    // An intermediate telemetry acknowledgement advances progress only. It
    // must not queue another pulse before the input scheduler releases/gaps.
    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK(shifter.is_shift_in_progress());
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.gear_burst_emitted_press_count(), 1u);

    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0); // first gear-up RELEASE
    clock->advance(std::chrono::milliseconds(25));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u); // second gear-up PRESS
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0); // second gear-up RELEASE
    CHECK(input.gear_burst_pulses_complete());
    CHECK(input.gear_burst_active()); // held until final telemetry acknowledgement

    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0); // burst-owned clutch RELEASE
}

TEST_CASE(shifter_multi_upshift_waits_for_delayed_telemetry_then_falls_back_from_last_confirmed_gear)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const auto clock = begin_multi_upshift_for_test(
        shifter, input, config, coasting, learner);
    emit_burst_pulses_for_test(input, clock, 2);
    CHECK(input.gear_burst_pulses_complete());

    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK(shifter.is_shift_in_progress());
    for (int i = 0; i < 44; ++i)
        shifter.on_gear_update(
            input, 4, 4, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    // The grace boundary relinquishes burst ownership. The burst-owned
    // clutch must reach SCS as RELEASE before any fallback gear input is queued.
    shifter.on_gear_update(
        input, 4, 4, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);
    CHECK(!input.gear_commands_idle());

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0); // burst clutch RELEASE
    CHECK(input.gear_commands_idle());

    shifter.on_gear_update(
        input, 4, 4, 6, config, coasting, learner, tracker, quiet_log);
    CHECK_EQ(input.pending_command(), InputDevice::Command::gear_up);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
}

TEST_CASE(shifter_multi_upshift_zero_progress_fallback_uses_acknowledged_single_steps)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const auto clock = begin_multi_upshift_for_test(
        shifter, input, config, coasting, learner);
    emit_burst_pulses_for_test(input, clock, 2);

    for (int i = 0; i < 44; ++i)
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    shifter.on_gear_update(
        input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!input.gear_burst_active());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);
    CHECK(!input.gear_commands_idle());

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0); // burst clutch RELEASE
    shifter.on_gear_update(
        input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK_EQ(input.pending_command(), InputDevice::Command::gear_up);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    // First adjacent acknowledgement schedules one, and only one, next step.
    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK_EQ(input.pending_command(), InputDevice::Command::gear_up);
    CHECK(shifter.is_shift_in_progress());

    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
}

TEST_CASE(shifter_multi_upshift_rejects_unprompted_intermediate_gear_readback_as_manual_override)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    begin_multi_upshift_for_test(shifter, input, config, coasting, learner);
    CHECK(shifter.is_shift_in_progress());
    CHECK(input.gear_burst_active());
    CHECK(input.is_clutch_held());

    // No clutch or gear-up event has reached SCS. An unrelated/manual
    // intermediate readback cannot be claimed as progress on a pulse that
    // EcoDrive has not emitted.
    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.remembered_gear(), 4);
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_not_found); // never emitted an unrequested gear pulse
}

TEST_CASE(shifter_reset_after_input_cancellation_abandons_a_clutch_held_burst)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const auto clock = begin_multi_upshift_for_test(
        shifter, input, config, coasting, learner);

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS
    clock->advance(std::chrono::milliseconds(25));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u); // gear-up PRESS remains outstanding

    // Production Telemetry reset paths cancel InputDevice first, then reset
    // Shifter. This order must abandon future pulses and preserve this RELEASE.
    input.cancel_pending_commands(false, false);
    shifter.reset();
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());

    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0); // outstanding gear-up RELEASE
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0); // clutch RELEASE
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(shifter_multi_upshift_fallback_preserves_a_competing_priority_command)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const auto clock = begin_multi_upshift_for_test(
        shifter, input, config, coasting, learner);
    emit_burst_pulses_for_test(input, clock, 2);

    // End the burst grace period. Clutch release is still pending, so the
    // gear fallback must not queue until that ownership transition completes.
    for (int i = 0; i < 45; ++i)
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!input.gear_burst_active());
    CHECK(shifter.is_shift_in_progress());
    CHECK(!input.gear_commands_idle());

    // These independent command slots are not covered by the ordinary gear
    // queue. The fallback must treat either one as occupied and leave them
    // untouched instead of queueing gear-up beside them.
    CHECK(input.request_command(InputDevice::Command::gear_drive));
    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));

    for (int i = 0; i < 120; ++i)
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);
    CHECK(input.is_gear_drive_pending());
    CHECK(input.is_gearbox_mode_toggle_pending());

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // burst clutch RELEASE first
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u); // mode toggle preserved
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u); // mode toggle RELEASE
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 6u); // Drive selection preserved
}

TEST_CASE(shifter_multi_upshift_aborts_if_input_pulses_do_not_drain)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    begin_multi_upshift_for_test(shifter, input, config, coasting, learner);

    // Neither clutch nor gear-up event is polled. The scheduler cannot drain,
    // so the controller cancels safely rather than starting fallback pulses.
    for (int i = 0; i < 120; ++i)
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!input.gear_burst_active());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);
    CHECK(!input.is_clutch_held());
    CHECK_EQ(tracker.metrics().total_shifts, 0u);
}

TEST_CASE(shifter_multi_upshift_manual_override_cancels_burst_but_preserves_button_release)
{
    Config config;
    config.multi_upshift_enabled = true;
    config.multi_upshift_max_gear = 5;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const auto clock = begin_multi_upshift_for_test(
        shifter, input, config, coasting, learner);

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    clock->advance(std::chrono::milliseconds(25));
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u); // gear-up PRESS awaits RELEASE

    shifter.on_gear_update(
        input, 2, 3, 6, config, coasting, learner, tracker, quiet_log,
        1.0f, 15.0f, standard_powertrain());
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!input.gear_burst_active());
    CHECK(!input.is_clutch_held());
    CHECK_EQ(coasting.remembered_gear(), 2);

    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0); // outstanding release is never discarded
    CHECK_EQ(poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
             SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_timeout_clears_recovery_gate)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    coasting.set_post_neutral_recovery(true);
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 1, true);
    CHECK(coasting.is_post_neutral_recovery());

    for (int i = 0; i < 119; ++i)
    {
        shifter.on_gear_update(
            input, 1, 1, 6, config, coasting, learner, tracker, quiet_log);
    }

    CHECK(shifter.is_shift_in_progress());
    CHECK(coasting.is_post_neutral_recovery());

    shifter.on_gear_update(
        input, 1, 1, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK(!coasting.is_post_neutral_recovery());
    CHECK_EQ(shifter.requested_gear(), 0);

}

TEST_CASE(shifter_post_neutral_cruise_recovery_queue_failure_clears_recovery_gate)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    coasting.set_post_neutral_recovery(true);
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 1, true);

    // Simulate another priority action occupying the single priority slot
    // when telemetry acknowledges the first recovery gear.
    CHECK(input.request_priority_gear_step(InputDevice::Command::gear_down));
    shifter.on_gear_update(
        input, 2, 1, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK(!coasting.is_post_neutral_recovery());
    CHECK_EQ(shifter.requested_gear(), 0);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_manual_override_clears_recovery_gate)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    coasting.set_post_neutral_recovery(true);
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 1, true);

    // Gear 6 is outside the expected 1->5 recovery sequence.
    shifter.on_gear_update(
        input, 6, 1, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK(!coasting.is_post_neutral_recovery());
    CHECK_EQ(coasting.remembered_gear(), 6);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_uses_priority_single_steps)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    const PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    coasting.set_post_neutral_recovery(true);
    CHECK(input.request_command(InputDevice::Command::cruise_resume));

    shifter.update_automatic_shifter(
        input, 1, 1000.0f, 15.0f, 0.0f, 0.0f, 0.0f,
        true, 15.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);

    // The priority slot emits one recovery step while normal gear commands
    // are still blocked by the cruise-resume sequence.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // Only after gear 2 is confirmed is the next recovery step queued.
    shifter.on_gear_update(
        input, 2, 1, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);

    // Every intermediate gear is acknowledged before the next priority
    // pulse. Once the selected final gear is confirmed, the post-neutral
    // recovery gate must close rather than keep searching for taller gears.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 3, 2, 6, config, coasting, learner, tracker, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK(!coasting.is_post_neutral_recovery());
}

TEST_CASE(shifter_post_neutral_cruise_recovery_defers_when_current_gear_ratio_is_missing)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[2] = 0.0f; // Current third gear ratio unavailable.

    coasting.set_post_neutral_recovery(true);
    shifter.update_automatic_shifter(
        input, 3, 1500.0f, 12.0f, 0.0f, 0.0f, 0.0f,
        true, 18.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(coasting.is_post_neutral_recovery());

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_does_not_skip_missing_intermediate_ratio)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[3] = 0.0f; // Fourth gear ratio is unavailable.

    coasting.set_post_neutral_recovery(true);
    shifter.update_automatic_shifter(
        input, 3, 1500.0f, 12.0f, 0.0f, 0.0f, 0.0f,
        true, 18.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // Fifth gear is safe at both speeds, but a 3->5 recovery would first
    // enter fourth gear, whose missing ratio prevents RPM verification.
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(coasting.is_post_neutral_recovery());

    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_checks_current_and_target_speed)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    coasting.set_post_neutral_recovery(true);

    shifter.update_automatic_shifter(
        input, 3, 1700.0f, 12.0f, 0.0f, 0.0f, 0.0f,
        true, 18.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // Gear 5 is safe at both 12 m/s and the 18 m/s cruise target. Gear 4
    // would exceed the safe ceiling at the cruise target; gear 6 would lug
    // below the minimum recovery RPM at the current speed.
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_respects_engine_rpm_limit)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.rpm_limit = 1250.0f;
    coasting.set_post_neutral_recovery(true);

    shifter.update_automatic_shifter(
        input, 3, 1500.0f, 15.0f, 0.0f, 0.0f, 0.0f,
        true, 15.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // The safe ceiling is 1100 RPM (engine limit minus 150). Fifth gear
    // would land around 1303 RPM, so sixth is the only acceptable target.
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_defers_when_target_speed_has_no_safe_gear)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    coasting.set_post_neutral_recovery(true);

    shifter.update_automatic_shifter(
        input, 3, 1700.0f, 12.0f, 0.0f, 0.0f, 0.0f,
        true, 22.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(coasting.is_post_neutral_recovery());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_allows_protective_load_downshift)
{
    Config config;
    config.adaptive_learning_enabled = false;
    config.grade_detection_enabled = true;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 5.0f;
    coasting.set_post_neutral_recovery(true);

    // A sustained loaded climb accumulates meaningful speed loss while the
    // cruise target remains too fast for any higher recovery gear to be safe.
    float speed = 18.0f;
    for (int i = 1; i <= 30; ++i)
    {
        speed = 18.0f - 0.025f * static_cast<float>(i);
        const float rpm = context.calculate_engine_rpm(6, speed);
        shifter.on_speed_sample(
            speed, -0.025f, 0.80f, 22.0f, 6, rpm,
            config, learner, quiet_log, 1.0f, context.rpm_limit, context);
    }

    const float current_rpm = context.calculate_engine_rpm(6, speed);
    shifter.update_automatic_shifter(
        input, 6, current_rpm, speed, -0.025f, 0.80f, 0.0f,
        true, 22.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::load_downshift);
    CHECK(coasting.is_post_neutral_recovery());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(shifter_post_neutral_cruise_recovery_defers_without_exact_ratios)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    coasting.set_post_neutral_recovery(true);

    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 15.0f, 0.0f, 0.0f, 0.0f,
        true, 18.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, PowertrainContext{});

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(coasting.is_post_neutral_recovery());

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_post_neutral_non_cruise_recovery_checks_next_gear_rpm_limit)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    coasting.set_post_neutral_recovery(true);

    shifter.update_automatic_shifter(
        input, 3, 1900.0f, 15.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // Fourth gear is predicted at about 1705 RPM, just above the 1700-RPM
    // recovery ceiling, so the high-RPM fallback must not request it.
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_accepts_normal_shift_acknowledgement_before_extended_timeout)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);

    // A normal shift may take longer than the old 40-update (0.67 s) limit.
    // Keep observing the old gear until just before the two-second 120-update limit.
    for (int i = 0; i < 119; ++i)
    {
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    }

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);

    // A late but valid acknowledgement must still complete the original
    // automatic shift instead of being mistaken for an external/manual change.
    shifter.on_gear_update(
        input, 5, 3, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(tracker.metrics().total_shifts, 2u);
    CHECK_EQ(tracker.metrics().automatic_upshifts, 2u);
}

TEST_CASE(shifter_times_out_an_unacknowledged_shift_even_without_gear_changes)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 3);
    CHECK(input.request_command(InputDevice::Command::gear_up));

    for (int i = 0; i < 119; ++i)
    {
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);
    }

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 5);
    shifter.on_gear_update(
        input, 3, 3, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // A gear update that arrives after the timeout is treated as an external
    // change. It must not continue the expired multi-step sequence.
    shifter.on_gear_update(
        input, 4, 3, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_manual_gear_change_aborts_in_gear_coasting)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, standard_powertrain(), quiet_log));

    // No EcoDrive shift is pending: the observed gear change is external.
    shifter.on_gear_update(
        input, 5, 6, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!coasting.is_in_gear_coasting());
    CHECK_EQ(coasting.remembered_gear(), 5);
}

TEST_CASE(shifter_coast_downshift_timeout_aborts_coasting_without_retry)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, standard_powertrain(), quiet_log));
    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::coast_downshift);

    for (int i = 0; i < 119; ++i)
    {
        shifter.on_gear_update(
            input, 6, 6, 6, config, coasting, learner, tracker, quiet_log);
    }

    CHECK(shifter.is_shift_in_progress());
    shifter.on_gear_update(
        input, 6, 6, 6, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
    CHECK(!coasting.is_in_gear_coasting());
    CHECK_EQ(shifter.requested_gear(), 0);
}

TEST_CASE(shifter_restore_timeout_allows_slow_neutral_engagement)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(1);
    shifter.set_shift_purpose(ShiftPurpose::restore);

    for (int i = 0; i < 119; ++i)
    {
        shifter.on_gear_update(
            input, 0, 0, 16, config, coasting, learner, tracker, quiet_log);
    }

    CHECK(shifter.is_shift_in_progress());
    shifter.on_gear_update(
        input, 0, 0, 16, config, coasting, learner, tracker, quiet_log);
    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(shifter_timeout_uses_elapsed_time_not_callback_count)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);

    // 239 half-updates total 119.5 update-equivalents: still below 120.
    for (int i = 0; i < 239; ++i)
        shifter.on_gear_update(
            input, 3, 3, 6, config, coasting, learner, tracker, quiet_log, 0.5f);

    CHECK(shifter.is_shift_in_progress());
    shifter.on_gear_update(
        input, 3, 3, 6, config, coasting, learner, tracker, quiet_log, 0.5f);
    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(shifter_manual_override_cancels_multi_step_and_remembers_actual_gear)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    scs_input_event_t event{};

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(5);
    shifter.set_shift_purpose(ShiftPurpose::automatic);
    shifter.set_multi_shift_active(true, 3);
    CHECK(input.request_command(InputDevice::Command::gear_up));

    // Deliver the first pulse before the driver intervenes. The override must
    // cancel the remaining burst steps, not just remove an unconsumed request.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    shifter.on_gear_update(
        input, 2, 3, 6, config, coasting, learner, tracker, quiet_log);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK_EQ(coasting.remembered_gear(), 2);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}

TEST_CASE(shifter_brake_downshift_setting_can_disable_brake_shifts)
{
    Config config;
    config.brake_downshift_enabled = false;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!shifter.is_shift_in_progress());
}
 

TEST_CASE(adaptive_learning_running_statistics_keep_double_precision_and_round_trip)
{
    AdaptiveLearner learner;
    double expected_mean = 0.0;
    double expected_m2 = 0.0;
    std::uint64_t count = 0;
    for (int i = 0; i < 20000; ++i)
    {
        const float requested_loss = (i % 2 == 0) ? 0.123456f : 0.123457f;
        const float observed_speed = 30.0f - requested_loss;
        const double actual_loss =
            static_cast<double>(30.0f - observed_speed);
        ++count;
        const double delta = actual_loss - expected_mean;
        expected_mean += delta / static_cast<double>(count);
        expected_m2 += delta * (actual_loss - expected_mean);

        learner.start_observation(4, 5, 30.0f, 0.3f, 0.0f);
        learner.finish_observation(
            observed_speed, (i % 2 == 0) ? 1300.001f : 1300.002f,
            false, false, {});
    }

    const auto& learned = learner.learning_for(4, 5, 0.3f, 0.0f);
    CHECK_EQ(learned.attempts, 20000u);
    CHECK_NEAR(learned.average_speed_loss, expected_mean, 1.0e-12);
    CHECK_NEAR(learned.speed_loss_m2, expected_m2, 1.0e-12);

    std::stringstream saved;
    CHECK(learner.save_to_stream(saved));
    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(saved));
    const auto& round_trip = restored.learning_for(4, 5, 0.3f, 0.0f);
    CHECK_NEAR(round_trip.average_speed_loss, expected_mean, 1.0e-12);
    CHECK_NEAR(round_trip.speed_loss_m2, expected_m2, 1.0e-12);
}

TEST_CASE(adaptive_learning_rejects_unbounded_acknowledgement_failure_counts)
{
    AdaptiveLearner learner;
    learner.start_observation(4, 5, 22.0f, 0.3f, 0.0f, 12000.0f);
    learner.record_shift_acknowledgement_failure();
    std::stringstream saved;
    CHECK(learner.save_to_stream(saved));

    std::istringstream input(saved.str());
    std::string header;
    std::string row;
    CHECK(static_cast<bool>(std::getline(input, header)));
    CHECK(static_cast<bool>(std::getline(input, row)));
    std::istringstream fields(row);
    std::vector<std::string> tokens;
    std::string token;
    while (fields >> token)
        tokens.push_back(token);
    CHECK_EQ(tokens.size(), 25u);
    if (tokens.size() == 25u)
    {
        // The failure count is independent of completed attempts, but has its
        // own persistence bound to reject corrupt or pathological values.
        tokens[9] = "1000001";
        std::ostringstream corrupt;
        corrupt << header << '\n';
        for (std::size_t i = 0; i < tokens.size(); ++i)
            corrupt << (i == 0 ? "" : " ") << tokens[i];
        corrupt << '\\n';
        AdaptiveLearner restored;
        std::istringstream corrupted_input(corrupt.str());
        CHECK(!restored.load_from_stream(corrupted_input));
        CHECK_EQ(restored.last_load_report().rejected_records, 1u);
    }
}

TEST_CASE(truck_knowledge_running_means_and_variance_use_double_precision)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "double-precision-learning";
    descriptor.forward_gears = 2;
    descriptor.differential_ratio = 3.0f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {3.0f, 1.0f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());

    double expected_mean = 0.0;
    double expected_m2 = 0.0;
    std::uint64_t count = 0;
    double expected_job_mean = 0.0;
    for (int i = 0; i < 20000; ++i)
    {
        const float acceleration = (i % 2 == 0) ? 0.5000f : 0.5001f;
        ++count;
        const double delta = static_cast<double>(acceleration) - expected_mean;
        expected_mean += delta / static_cast<double>(count);
        expected_m2 += delta * (static_cast<double>(acceleration) - expected_mean);
        CHECK(catalog.record_gear_observation(
            card, 2, 12000.0f, acceleration, 1300.0f, 30.0f,
            0.5f, 0.0f));

        const float loss = (i % 2 == 0) ? 0.123456f : 0.123457f;
        expected_job_mean +=
            (static_cast<double>(loss) - expected_job_mean) /
            static_cast<double>(i + 1);
        CHECK(catalog.record_job(card, 12000.0f, loss, 1));
    }

    const auto& performance =
        catalog.cards()[card].gear_performance[1][1][1];
    CHECK_EQ(performance.quality_samples, 20000u);
    CHECK_NEAR(performance.quality_mean_acceleration_mps2,
               expected_mean, 1.0e-12);
    CHECK_NEAR(performance.acceleration_variance,
               expected_m2 / static_cast<double>(count - 1), 1.0e-12);
    CHECK_NEAR(catalog.cards()[card].load_history[1].average_speed_loss,
               expected_job_mean, 1.0e-12);

    std::stringstream saved;
    CHECK(catalog.save_to_stream(saved));
    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(saved));
    const auto& restored_performance =
        restored.cards()[card].gear_performance[1][1][1];
    CHECK_NEAR(restored_performance.quality_mean_acceleration_mps2,
               expected_mean, 1.0e-12);
    CHECK_NEAR(restored_performance.acceleration_variance,
               expected_m2 / static_cast<double>(count - 1), 1.0e-12);
    CHECK_NEAR(restored.cards()[card].load_history[1].average_speed_loss,
               expected_job_mean, 1.0e-12);
}

TEST_CASE(shifter_brake_downshift_allows_auto_clutch_but_respects_player_clutch)
{
    Config config;
    const PowertrainContext context = standard_powertrain();

    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        for (int i = 0; i < 3; ++i)
            shifter.on_brake_sample(0.5f, config);

        // The game disengages its automatic clutch while braking, but the
        // physical clutch pedal remains released.
        shifter.update_automatic_shifter(
            input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 1.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.0f, 1, 0.0f, true);

        CHECK(shifter.is_shift_in_progress());
        CHECK_EQ(shifter.requested_gear(), 5);
        CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    }

    {
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        for (int i = 0; i < 3; ++i)
            shifter.on_brake_sample(0.5f, config);

        // A real player clutch-pedal press must still block the brake shift.
        shifter.update_automatic_shifter(
            input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 1.0f,
            false, 0.0f, false, 1, false, 6,
            config, coasting, learner, quiet_log, context,
            1.0f, 0.35f, 1, 0.0f, true);

        CHECK(!shifter.is_shift_in_progress());
        CHECK_EQ(shifter.requested_gear(), 0);
        scs_input_event_t event{};
        CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
    }
}

TEST_CASE(shifter_other_shift_purposes_remain_blocked_by_effective_clutch)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.retarder_level = 2;

    // The player clutch pedal is released, but without service braking the
    // game's effective clutch interlock must continue to block RETARDER shifts.
    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 1.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 1, 0.0f, true);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(shifter_does_not_upshift_on_simulated_throttle_without_pedal_input)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();
    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));

    // ATS can report residual/effective throttle while the actual pedal is at
    // zero. During an active in-gear coast phase it must not cause an upshift
    // that restarts gear hunting.
    shifter.update_automatic_shifter(
        input, 6, 1200.0f, 18.0f, 0.05f, 0.35f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 1, 0.0f, true);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(shifter_transient_neutral_grace_covers_non_brake_downshifts)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    std::vector<std::string> messages;

    shifter.set_shift_in_progress(true);
    shifter.set_requested_gear(4);
    shifter.set_shift_purpose(ShiftPurpose::load_downshift);

    shifter.on_gear_update(
        input, 0, 6, 6, config, coasting, learner, tracker,
        [&messages](const char* message) { messages.emplace_back(message); },
        1.0f, 18.0f, standard_powertrain());

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& message)
    {
        return message.find("downshift entered transient Neutral wait") != std::string::npos;
    }));
    CHECK(std::none_of(messages.begin(), messages.end(), [](const std::string& message)
    {
        return message.find("manual override -> gear 0") != std::string::npos;
    }));
}

TEST_CASE(frame_processor_empty_logger_is_safe_for_sailing_and_coast_multistep)
{
    {
        Config config;
        config.shift_logging = true;
        InputDevice input;
        Shifter shifter;
        CoastingController coasting;
        AdaptiveLearner learner;
        TripTracker tracker;
        TelemetryFrameProcessor processor(input, shifter, coasting, learner, tracker);
        TelemetryFrameInput frame;
        frame.current_gear = 6;
        frame.rpm = 1200.0f;
        frame.speed = 20.0f;
        frame.cruise = 18.0f;
        frame.max_gear = 6;
        frame.min_gear = 1;
        frame.elapsed_updates = 1.0f;
        frame.driver_throttle_available = true;
        frame.driver_throttle = 0.0f;
        frame.sim_throttle = 0.0f;
        PowertrainContext incomplete_ratios;
        for (int i = 0; i < 60; ++i)
            coasting.on_throttle_sample(0.0f, 0.0f, 6, false, config, 1.0f);
        int previous_gear = 6;
        float previous_cruise = 0.0f;

        // The warning path for incomplete cruise-sailing ratios used to call
        // the optional logger without checking whether it was populated.
        processor.process(
            frame, config, incomplete_ratios,
            previous_gear, previous_cruise, TelemetryFrameProcessor::Logger{});
        CHECK_EQ(previous_gear, 6);
    }

    {
        Config config;
        config.shift_logging = true;
        config.restore_wait_updates = 1;
        InputDevice input;
        Shifter shifter;
        CoastingController coasting;
        AdaptiveLearner learner;
        TripTracker tracker;
        PowertrainContext context = standard_powertrain();
        CHECK(coasting.start_coasting(
            6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));

        TelemetryFrameProcessor processor(input, shifter, coasting, learner, tracker);
        TelemetryFrameInput frame;
        frame.current_gear = 6;
        frame.rpm = 1200.0f;
        frame.speed = 18.0f;
        frame.max_gear = 6;
        frame.min_gear = 1;
        frame.elapsed_updates = 1.0f;
        frame.driver_throttle_available = true;
        frame.driver_throttle = 0.0f;
        frame.sim_throttle = 0.0f;
        int previous_gear = 6;
        float previous_cruise = 0.0f;

        // The multi-step COAST diagnostic is also optional when no file logger
        // is configured; it must not throw std::bad_function_call.
        processor.process(
            frame, config, context,
            previous_gear, previous_cruise, TelemetryFrameProcessor::Logger{});
        CHECK(shifter.is_shift_in_progress());
        CHECK_EQ(shifter.requested_gear(), 4);
    }
}

TEST_CASE(coast_downshift_brake_takeover_keeps_its_inflight_gear_pulse_owned)
{
    Config config;
    config.shift_logging = true;
    config.restore_wait_updates = 1;
    InputDevice input;
    Shifter shifter;
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    PowertrainContext context = standard_powertrain();
    TelemetryFrameProcessor processor(input, shifter, coasting, learner, tracker);
    std::vector<std::string> messages;
    TelemetryFrameProcessor::Logger logger =
        [&messages](const char* message) { messages.emplace_back(message); };

    CHECK(coasting.start_coasting(
        6, 18.0f, 1200.0f, 1, 6, config, context, quiet_log));
    bool shift_in_progress = false;
    int requested_gear = 0;
    ShiftPurpose shift_purpose = ShiftPurpose::none;
    float shift_wait_updates = 0.0f;
    coasting.update_gear_coasting(
        input, 6, 18.0f, 1200.0f, 1, 6, 0.0f, config, quiet_log,
        shift_in_progress, requested_gear, shift_purpose, shift_wait_updates,
        context, 1.0f);
    CHECK(shift_in_progress);
    CHECK_EQ(requested_gear, 4);
    CHECK_EQ(shift_purpose, ShiftPurpose::coast_downshift);
    shifter.set_shift_in_progress(shift_in_progress);
    shifter.set_requested_gear(requested_gear);
    shifter.set_shift_purpose(shift_purpose);
    shifter.set_shift_wait_updates(shift_wait_updates);
    shifter.set_multi_shift_active(true, 6);

    // The first adjacent geardown has already been delivered to SCS. Its
    // RELEASE is delivered before the braking takeover is observed.
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK_EQ(event.value_bool.value, 0);

    TelemetryFrameInput frame;
    frame.current_gear = 6;
    frame.rpm = 1200.0f;
    frame.speed = 18.0f;
    frame.max_gear = 6;
    frame.min_gear = 1;
    frame.elapsed_updates = 1.0f;
    frame.driver_throttle_available = true;
    frame.driver_throttle = 0.0f;
    frame.sim_throttle = 0.0f;
    frame.brake = 0.5f;
    frame.brake_fresh = true;
    int previous_gear = 6;
    float previous_cruise = 0.0f;

    processor.process(frame, config, context, previous_gear, previous_cruise, logger);
    processor.process(frame, config, context, previous_gear, previous_cruise, logger);
    frame.current_gear = 5;
    processor.process(frame, config, context, previous_gear, previous_cruise, logger);

    CHECK(!coasting.is_in_gear_coasting());
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 4);
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::coast_downshift);
    CHECK(std::none_of(messages.begin(), messages.end(), [](const std::string& message)
    {
        return message.find("manual override -> gear 5") != std::string::npos ||
               message.find("manual override -> gear 0") != std::string::npos;
    }));

    // Brake takeover preserves the existing in-flight transaction, so the
    // next sequential pulse is still scheduled only after gear 5 is confirmed.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 1u);
    CHECK(event.value_bool.value != 0);
}

TEST_CASE(file_path_utils_normalizes_long_paths_before_extended_prefixing)
{
    std::string path = "C:/";
    for (int i = 0; i < 14; ++i)
        path += "component_" + std::to_string(i) + "_abcdefghijklmno/";
    path += "discard_me/../final_component";

    const std::filesystem::path native = native_path_from_utf8(path);
    const std::wstring wide = native.native();
    CHECK(wide.rfind(L"\\\\?\\", 0) == 0);
    CHECK(wide.find(L'/') == std::wstring::npos);
    CHECK(wide.find(L"\\discard_me\\") == std::wstring::npos);
    CHECK(wide.find(L"\\..") == std::wstring::npos);
}


TEST_CASE(shifter_brake_downshift_continues_through_crawl_band)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios = {15.0f, 6.0f, 4.0f, 2.2f, 1.3f, 1.0f};

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    // 1.0 m/s is below the old 1.5 m/s cutoff but still allows a verified,
    // ratio-safe low-gear selection on this representative 6-speed set.
    shifter.update_automatic_shifter(
        input, 6, 900.0f, 1.0f, -0.1f, 0.0f, 1.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context,
        1.0f, 0.0f, 1, 0.0f, true);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 2); // Four-step burst cap from 6th.
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::brake_downshift);
    CHECK(input.gear_burst_active());
}

TEST_CASE(shifter_brake_downshift_missing_ratio_is_fail_closed_and_logged)
{
    Config config;
    config.shift_logging = true;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios[4] = 0.0f;
    std::vector<std::string> messages;

    for (int i = 0; i < 3; ++i)
        shifter.on_brake_sample(0.5f, config);

    shifter.update_automatic_shifter(
        input, 6, 1600.0f, 20.0f, 0.0f, 0.0f, 0.0f,
        false, 0.0f, false, 1, false, 6,
        config, coasting, learner,
        [&messages](const char* message) { messages.emplace_back(message); },
        context, 1.0f, 0.0f, 1, 0.0f, true);

    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 0);
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& message)
    {
        return message.find("brake downshift withheld") != std::string::npos &&
               message.find("fail-closed") != std::string::npos;
    }));
    scs_input_event_t event{};
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}


TEST_CASE(trip_tracker_flushes_partial_fuel_interval_and_reports_n_a_average)
{
    TripTracker tracker;
    const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(100));
    tracker.on_fuel_sample(100.0f, start);
    tracker.on_fuel_sample(99.5f, start + std::chrono::seconds(30));

    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    tracker.flush_pending_fuel_accounting();
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.5f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.5f, 0.001f);

    // Repeated flushes must not count the same sub-minute consumption twice.
    tracker.flush_pending_fuel_accounting();
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.5f, 0.001f);

    std::vector<std::string> messages;
    tracker.log_report(
        "Truck", "Test", "test", 6,
        [&messages](const char* message) { messages.emplace_back(message); });
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& message)
    {
        return message.find("Fuel Consumed: 0.50 L (avg n/a)") != std::string::npos;
    }));
    CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string& message)
    {
        return message.find("0.50 L fuel (n/a)") != std::string::npos;
    }));
}

TEST_CASE(trip_tracker_reset_job_commits_pending_fuel_to_session)
{
    TripTracker tracker;
    const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(200));
    tracker.on_fuel_sample(80.0f, start);
    tracker.on_fuel_sample(79.8f, start + std::chrono::seconds(20));

    tracker.reset_job();

    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.0f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.2f, 0.001f);
}


TEST_CASE(adaptive_learner_rejects_oversized_and_excess_records_transactionally)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(39.6f, 1300.0f, false, false, {});
    }
    const std::uint64_t before = learner.total_observations();
    CHECK(before > 0);

    const std::string huge_row(1025, '7');
    std::istringstream oversized("ECODRIVE_LEARNING 3\n" + huge_row + "\n");
    CHECK(!learner.load_from_stream(oversized));
    CHECK_EQ(learner.total_observations(), before);

    std::ostringstream too_many;
    too_many << "ECODRIVE_LEARNING 3\n";
    for (std::size_t i = 0; i <= 33u * 33u * 4u * 3u; ++i)
        too_many << "0 1 1 0.1 1200\n";
    std::istringstream excess_rows(too_many.str());
    CHECK(!learner.load_from_stream(excess_rows));
    CHECK_EQ(learner.total_observations(), before);
}


TEST_CASE(trip_tracker_fuel_baseline_reset_commits_outgoing_vehicle_delta)
{
    TripTracker tracker;
    const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(300));
    tracker.on_fuel_sample(60.0f, start);
    tracker.on_fuel_sample(59.7f, start + std::chrono::seconds(35));

    tracker.reset_fuel_baseline();

    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.3f, 0.001f);
    CHECK_NEAR(tracker.session_metrics().fuel_consumed, 0.3f, 0.001f);
    CHECK_NEAR(tracker.metrics().current_fuel, -1.0f, 0.001f);

    tracker.on_fuel_sample(140.0f, start + std::chrono::seconds(40));
    CHECK_NEAR(tracker.metrics().fuel_consumed, 0.3f, 0.001f);
}

int main(int argc, char** argv)
{
    std::string filter;
    std::string exclude;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument = argv[index] ? argv[index] : "";
        if ((argument == "--filter" || argument == "--exclude") &&
            index + 1 < argc)
        {
            const std::string value = argv[++index] ? argv[index] : "";
            if (argument == "--filter")
                filter = value;
            else
                exclude = value;
        }
        else
        {
            std::cerr << "Usage: ecodrive_unit_tests [--filter name] [--exclude name]\\n";
            return 2;
        }
    }
    return test::run_all(filter, exclude);
}


TEST_CASE(truck_knowledge_requires_matching_identity_and_transmission_geometry)
{
    TruckKnowledgeDescriptor base;
    base.identity = "scs.truck.a";
    base.brand = "Brand";
    base.name = "Model";
    base.forward_gears = 4;
    base.differential_ratio = 3.2f;
    base.rpm_limit = 2300.0f;
    base.forward_ratios = {4.0f, 3.0f, 2.0f, 1.5f};

    CHECK(TruckKnowledgeCatalog::valid_descriptor(base));
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(base, base),
        TruckKnowledgeMatch::exact);

    TruckKnowledgeDescriptor similar = base;
    similar.forward_ratios[1] = 2.97f;
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(base, similar),
        TruckKnowledgeMatch::similar);

    TruckKnowledgeDescriptor unsafe = base;
    unsafe.forward_ratios[1] = 2.80f;
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(base, unsafe),
        TruckKnowledgeMatch::none);

    unsafe = base;
    unsafe.identity = "scs.truck.b";
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(base, unsafe),
        TruckKnowledgeMatch::none);

    unsafe = base;
    unsafe.forward_gears = 5;
    unsafe.forward_ratios.push_back(1.2f);
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(base, unsafe),
        TruckKnowledgeMatch::none);
}

TEST_CASE(truck_knowledge_catalog_keeps_exact_cards_and_separates_similar_transmissions)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor base;
    base.identity = "truck";
    base.forward_gears = 3;
    base.differential_ratio = 3.0f;
    base.rpm_limit = 2200.0f;
    base.forward_ratios = {3.0f, 2.0f, 1.0f};

    const std::size_t first = catalog.upsert(base);
    CHECK(first != TruckKnowledgeCatalog::invalid_index());
    CHECK_EQ(catalog.cards().size(), 1u);
    CHECK_EQ(catalog.upsert(base), first);
    CHECK_EQ(catalog.cards().size(), 1u);

    TruckKnowledgeDescriptor similar = base;
    similar.forward_ratios[1] = 1.96f;
    CHECK_EQ(catalog.find(similar).match, TruckKnowledgeMatch::similar);
    const std::size_t separate = catalog.upsert(similar);
    CHECK(separate != first);
    CHECK_EQ(catalog.cards().size(), 2u);
}

TEST_CASE(truck_knowledge_compatible_prior_uses_complete_geometry_and_best_deterministic_match)
{
    constexpr std::uint64_t NOW = 2000000000ULL;
    TruckKnowledgeDescriptor current;
    current.identity = "current-truck";
    current.forward_gears = 4;
    current.differential_ratio = 3.20f;
    current.rpm_limit = 2300.0f;
    current.forward_ratios = {4.0f, 3.0f, 2.0f, 1.5f};

    const auto add_trained_card = [](TruckKnowledgeCatalog& catalog,
                                     TruckKnowledgeDescriptor descriptor,
                                     std::uint64_t last_used)
    {
        const std::size_t card = catalog.upsert(descriptor);
        CHECK(card != TruckKnowledgeCatalog::invalid_index());
        CHECK(catalog.record_valid_driving(card, 300.0, 30));
        for (int sample = 0; sample < 16; ++sample)
        {
            CHECK(catalog.record_gear_observation(
                card, 1, 20000.0f, 0.65f, 1450.0f, 20.0f, 0.65f, 2.0f));
            CHECK(catalog.record_gear_observation(
                card, 2, 20000.0f, 0.55f, 1200.0f, 20.0f, 0.65f, 2.0f));
            CHECK(catalog.record_gear_observation(
                card, 3, 20000.0f, 0.45f, 1050.0f, 20.0f, 0.65f, 2.0f));
            CHECK(catalog.record_gear_observation(
                card, 4, 20000.0f, 0.35f, 900.0f, 20.0f, 0.65f, 2.0f));
        }
        catalog.cards()[card].last_used_unix_seconds = last_used;
        // A vehicle-specific calibration is intentionally present on the
        // donor and must never be exposed as part of the compatibility result.
        CHECK(catalog.record_wheel_radius(card, 0.61f, 20));
        return card;
    };

    TruckKnowledgeDescriptor farther = current;
    farther.identity = "donor-farther";
    farther.forward_ratios[0] *= 1.020f;
    farther.differential_ratio *= 1.020f;

    TruckKnowledgeDescriptor closer = current;
    closer.identity = "donor-closer";
    closer.forward_ratios[0] *= 1.005f;
    closer.differential_ratio *= 1.005f;

    TruckKnowledgeCatalog forward_order;
    add_trained_card(forward_order, farther, NOW - 86400ULL);
    const std::size_t closer_index =
        add_trained_card(forward_order, closer, NOW - 86400ULL);

    const TruckKnowledgeSelection selected =
        forward_order.find_compatible_prior(current, NOW);
    CHECK_EQ(selected.match, TruckKnowledgeMatch::similar);
    CHECK_EQ(selected.card_index, closer_index);
    CHECK(selected.similarity_score > 0.0f);
    CHECK(selected.similarity_score < 0.5f);
    CHECK(selected.confidence > 0.0f);
    CHECK(selected.confidence < 1.0f);
    CHECK_EQ(
        selected.evidence_timestamp_unix_seconds, NOW - 86400ULL);
    CHECK_EQ(selected.evidence_age_seconds, 86400ULL);

    TruckKnowledgeCatalog reverse_order;
    const std::size_t closer_reverse =
        add_trained_card(reverse_order, closer, NOW - 86400ULL);
    add_trained_card(reverse_order, farther, NOW - 86400ULL);
    const TruckKnowledgeSelection reverse_selected =
        reverse_order.find_compatible_prior(current, NOW);
    CHECK_EQ(reverse_selected.match, TruckKnowledgeMatch::similar);
    CHECK_EQ(reverse_selected.card_index, closer_reverse);
    CHECK_NEAR(
        reverse_selected.similarity_score, selected.similarity_score, 0.000001f);

    // Repeated evaluation ages confidence; evidence older than 180 days is
    // not eligible even when its geometry is otherwise very close.
    const TruckKnowledgeSelection aged =
        forward_order.find_compatible_prior(current, NOW + 45ULL * 86400ULL);
    CHECK(aged.confidence < selected.confidence);
    CHECK_EQ(
        forward_order.find_compatible_prior(
            current, NOW + 181ULL * 86400ULL).match,
        TruckKnowledgeMatch::none);

    // Missing or incomplete geometry is unknown, not a match. Differential
    // absence is not interchangeable with a known final-drive ratio.
    TruckKnowledgeDescriptor missing_ratios = current;
    missing_ratios.identity = "missing-ratios";
    missing_ratios.forward_ratios[2] = 0.0f;
    TruckKnowledgeCatalog missing_ratio_catalog;
    add_trained_card(
        missing_ratio_catalog, missing_ratios, NOW - 100ULL);
    CHECK_EQ(
        missing_ratio_catalog.find_compatible_prior(current, NOW).match,
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor missing_differential = current;
    missing_differential.identity = "missing-differential";
    missing_differential.differential_ratio = 0.0f;
    TruckKnowledgeCatalog missing_diff_catalog;
    add_trained_card(
        missing_diff_catalog, missing_differential, NOW - 100ULL);
    CHECK_EQ(
        missing_diff_catalog.find_compatible_prior(current, NOW).match,
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor wrong_gear_count = current;
    wrong_gear_count.identity = "wrong-gears";
    wrong_gear_count.forward_gears = 5;
    wrong_gear_count.forward_ratios.push_back(1.2f);
    TruckKnowledgeCatalog gear_count_catalog;
    add_trained_card(
        gear_count_catalog, wrong_gear_count, NOW - 100ULL);
    CHECK_EQ(
        gear_count_catalog.find_compatible_prior(current, NOW).match,
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor wrong_order = current;
    wrong_order.identity = "wrong-order";
    std::swap(wrong_order.forward_ratios[1], wrong_order.forward_ratios[2]);
    TruckKnowledgeCatalog ratio_order_catalog;
    add_trained_card(ratio_order_catalog, wrong_order, NOW - 100ULL);
    CHECK_EQ(
        ratio_order_catalog.find_compatible_prior(current, NOW).match,
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor wrong_differential = current;
    wrong_differential.identity = "wrong-differential";
    wrong_differential.differential_ratio *= 1.04f;
    TruckKnowledgeCatalog differential_catalog;
    add_trained_card(
        differential_catalog, wrong_differential, NOW - 100ULL);
    CHECK_EQ(
        differential_catalog.find_compatible_prior(current, NOW).match,
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor wrong_rpm_limit = current;
    wrong_rpm_limit.identity = "wrong-rpm-limit";
    wrong_rpm_limit.rpm_limit *= 1.08f;
    TruckKnowledgeCatalog rpm_catalog;
    add_trained_card(rpm_catalog, wrong_rpm_limit, NOW - 100ULL);
    CHECK_EQ(
        rpm_catalog.find_compatible_prior(current, NOW).match,
        TruckKnowledgeMatch::none);
}

TEST_CASE(truck_knowledge_compatible_prior_prefers_exact_identity_geometry)
{
    constexpr std::uint64_t NOW = 2000000000ULL;
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor current;
    current.identity = "same-truck";
    current.forward_gears = 2;
    current.differential_ratio = 3.0f;
    current.rpm_limit = 2200.0f;
    current.forward_ratios = {3.0f, 1.0f};

    TruckKnowledgeDescriptor similar = current;
    similar.identity = "same-truck";
    similar.forward_ratios[0] *= 1.01f;
    const std::size_t donor = catalog.upsert(similar);
    CHECK(catalog.record_valid_driving(donor, 300.0, 30));
    for (int sample = 0; sample < 16; ++sample)
    {
        CHECK(catalog.record_gear_observation(
            donor, 1, 10000.0f, 0.5f, 1300.0f, 15.0f, 0.6f, 1.0f));
        CHECK(catalog.record_gear_observation(
            donor, 2, 10000.0f, 0.4f, 1000.0f, 15.0f, 0.6f, 1.0f));
    }
    catalog.cards()[donor].last_used_unix_seconds = NOW - 100;

    const std::size_t exact = catalog.upsert(current);
    CHECK(exact != TruckKnowledgeCatalog::invalid_index());
    const TruckKnowledgeSelection selected =
        catalog.find_compatible_prior(current, NOW);
    CHECK_EQ(selected.match, TruckKnowledgeMatch::exact);
    CHECK_EQ(selected.card_index, exact);
    CHECK_NEAR(selected.confidence, 1.0f, 0.0001f);

    // When the exact card already exists, an explicit warm-up reload can still
    // resolve a similar transmission variant of the same truck identity.
    const TruckKnowledgeSelection same_identity_variant =
        catalog.find_compatible_prior(
            current, NOW,
            TruckKnowledgeCatalog::descriptor_fingerprint(similar));
    CHECK_EQ(
        same_identity_variant.match, TruckKnowledgeMatch::similar);
    CHECK_EQ(same_identity_variant.card_index, donor);
}

TEST_CASE(truck_knowledge_reset_card_preserves_identity_and_other_cards_and_exports_one_card)
{
    TruckKnowledgeDescriptor active;
    active.identity = "admin-reset-active";
    active.brand = "Test";
    active.name = "Active 8-speed";
    active.forward_gears = 8;
    active.differential_ratio = 3.20f;
    active.rpm_limit = 2300.0f;
    active.forward_ratios = {4.0f, 3.0f, 2.4f, 1.9f, 1.55f, 1.25f, 1.0f, 0.82f};

    TruckKnowledgeDescriptor other = active;
    other.identity = "admin-reset-other";
    other.name = "Other 8-speed";

    TruckKnowledgeCatalog catalogue;
    const std::size_t active_index = catalogue.upsert(active);
    const std::size_t other_index = catalogue.upsert(other);
    CHECK(catalogue.record_valid_driving(active_index, 300.0, 40));
    CHECK(catalogue.record_wheel_radius(active_index, 0.63f, 20));
    CHECK(catalogue.record_gear_observation(
        active_index, 1, 20000.0f, 0.60f, 1450.0f, 20.0f, 0.55f, 1.0f));
    CHECK(catalogue.record_valid_driving(other_index, 120.0, 12));
    CHECK(catalogue.record_gear_observation(
        other_index, 2, 18000.0f, 0.50f, 1300.0f, 18.0f, 0.50f, 0.0f));
    catalogue.cards()[active_index].borrowed_source_identity = "donor";
    catalogue.cards()[active_index].borrowed_source_profile_fingerprint = "donor-fingerprint";
    catalogue.cards()[active_index].borrowed_similarity_score = 0.25f;
    catalogue.cards()[active_index].borrowed_confidence = 0.75f;
    catalogue.cards()[active_index].borrowed_evidence_timestamp_unix_seconds = 1000u;
    catalogue.cards()[active_index].borrowed_evidence_age_seconds = 120u;

    std::ostringstream one_card_snapshot;
    CHECK(catalogue.save_card_to_stream(active_index, one_card_snapshot));
    TruckKnowledgeCatalog imported;
    std::istringstream one_card_input(one_card_snapshot.str());
    CHECK(imported.load_from_stream(one_card_input));
    CHECK_EQ(imported.cards().size(), 1u);
    CHECK_EQ(imported.cards()[0].descriptor.identity, active.identity);
    CHECK_EQ(imported.cards()[0].valid_driving_seconds, 300u);
    CHECK_EQ(imported.cards()[0].wheel_radius_samples, 20u);
    CHECK_EQ(imported.cards()[0].borrowed_source_identity, std::string("donor"));

    CHECK(catalogue.reset_card(active_index));
    const TruckKnowledgeCard& reset = catalogue.cards()[active_index];
    CHECK_EQ(reset.descriptor.identity, active.identity);
    CHECK_EQ(TruckKnowledgeCatalog::descriptor_fingerprint(reset.descriptor),
        TruckKnowledgeCatalog::descriptor_fingerprint(active));
    CHECK_EQ(reset.valid_driving_seconds, 0u);
    CHECK_EQ(reset.accepted_observations, 0u);
    CHECK_EQ(reset.wheel_radius_samples, 0u);
    CHECK_NEAR(reset.calibrated_wheel_radius, 0.0f, 0.0001f);
    CHECK(reset.shift_quality.empty());
    CHECK(reset.borrowed_source_identity.empty());
    CHECK(!catalogue.training_complete(active_index));
    CHECK_EQ(catalogue.total_gear_observations(active_index), 0u);

    CHECK_EQ(catalogue.cards()[other_index].descriptor.identity, other.identity);
    CHECK_EQ(catalogue.cards()[other_index].valid_driving_seconds, 120u);
    CHECK_EQ(catalogue.total_gear_observations(other_index), 1u);
    CHECK(!catalogue.reset_card(999u));
}

TEST_CASE(truck_knowledge_v4_persists_borrowed_prior_provenance_without_copying_local_observations)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "destination-truck";
    descriptor.forward_gears = 2;
    descriptor.differential_ratio = 3.1f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {3.0f, 1.0f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());
    CHECK(catalog.record_valid_driving(card, 120.0, 12));
    catalog.cards()[card].borrowed_source_identity = "donor-truck";
    TruckKnowledgeDescriptor donor_descriptor = descriptor;
    donor_descriptor.identity = "donor-truck";
    donor_descriptor.forward_ratios[0] *= 1.01f;
    catalog.cards()[card].borrowed_source_profile_fingerprint =
        TruckKnowledgeCatalog::descriptor_fingerprint(donor_descriptor);
    catalog.cards()[card].borrowed_similarity_score = 0.125f;
    catalog.cards()[card].borrowed_confidence = 0.625f;
    catalog.cards()[card].borrowed_evidence_timestamp_unix_seconds =
        1900000000ULL;
    catalog.cards()[card].borrowed_evidence_age_seconds = 86400ULL;

    std::stringstream saved;
    CHECK(catalog.save_to_stream(saved));
    CHECK(saved.str().find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);
    CHECK(saved.str().find("PRIOR 0 \"donor-truck\"") != std::string::npos);

    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(saved));
    CHECK_EQ(restored.cards().size(), 1u);
    const auto& recovered = restored.cards()[0];
    CHECK_EQ(recovered.borrowed_source_identity, "donor-truck");
    CHECK_EQ(
        recovered.borrowed_source_profile_fingerprint,
        TruckKnowledgeCatalog::descriptor_fingerprint(donor_descriptor));
    CHECK_NEAR(recovered.borrowed_similarity_score, 0.125f, 0.0001f);
    CHECK_NEAR(recovered.borrowed_confidence, 0.625f, 0.0001f);
    CHECK_EQ(
        recovered.borrowed_evidence_timestamp_unix_seconds,
        1900000000ULL);
    CHECK_EQ(recovered.borrowed_evidence_age_seconds, 86400ULL);
    CHECK_EQ(recovered.valid_driving_seconds, 120u);
    CHECK_EQ(recovered.accepted_observations, 12u);
    CHECK_EQ(catalog.total_gear_observations(card), 0u);
    CHECK_EQ(restored.total_gear_observations(0), 0u);
}

TEST_CASE(truck_knowledge_v4_migrates_prior_metadata_without_shift_quality_rows)
{
    std::istringstream legacy(
        "ECODRIVE_TRUCK_KNOWLEDGE 4\n"
        "CARD \"legacy-v4\" \"Brand\" \"Truck\" 2 3.0 2300 0 0 300 30 1 1900000000 2 3.0 1.0\n"
        "PRIOR 0 \"donor-v4\" \"legacy-donor-fingerprint\" 0.125 0.625 1900000000 86400\n");
    TruckKnowledgeCatalog catalog;
    CHECK(catalog.load_from_stream(legacy));
    CHECK_EQ(catalog.cards().size(), 1u);
    CHECK_EQ(catalog.cards()[0].borrowed_source_identity, "donor-v4");
    CHECK_EQ(
        catalog.cards()[0].borrowed_source_profile_fingerprint,
        "legacy-donor-fingerprint");
    CHECK_NEAR(catalog.cards()[0].borrowed_similarity_score, 0.125f, 0.0001f);
    CHECK_NEAR(catalog.cards()[0].borrowed_confidence, 0.625f, 0.0001f);
    CHECK(catalog.cards()[0].shift_quality.empty());

    std::stringstream migrated;
    CHECK(catalog.save_to_stream(migrated));
    CHECK(migrated.str().find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);

    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(migrated));
    CHECK_EQ(restored.cards()[0].borrowed_source_identity, "donor-v4");
    CHECK_EQ(restored.cards()[0].borrowed_source_profile_fingerprint,
             "legacy-donor-fingerprint");
    CHECK(restored.cards()[0].shift_quality.empty());
}


TEST_CASE(truck_knowledge_v3_migrates_without_borrowed_prior_provenance)
{
    std::istringstream legacy(
        "ECODRIVE_TRUCK_KNOWLEDGE 3\n"
        "CARD \"legacy-v3\" \"\" \"\" 2 3.0 2300 0 0 300 30 1 1900000000 2 3.0 1.0\n");
    TruckKnowledgeCatalog catalog;
    CHECK(catalog.load_from_stream(legacy));
    CHECK_EQ(catalog.cards().size(), 1u);
    CHECK(catalog.cards()[0].borrowed_source_identity.empty());
    CHECK_NEAR(catalog.cards()[0].borrowed_similarity_score, 0.0f, 0.001f);
    std::stringstream migrated;
    CHECK(catalog.save_to_stream(migrated));
    CHECK(migrated.str().find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);
}

TEST_CASE(truck_knowledge_training_requires_both_valid_time_and_observations)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "truck";
    descriptor.forward_gears = 2;
    descriptor.differential_ratio = 3.0f;
    descriptor.forward_ratios = {3.0f, 1.0f};
    const std::size_t card = catalog.upsert(descriptor);

    CHECK(!catalog.training_complete(card));
    CHECK_EQ(TruckKnowledgeCatalog::NEW_TRUCK_TRAINING_SECONDS, 300u);
    CHECK(catalog.record_valid_driving(card, 299.0, 29));
    CHECK(!catalog.training_complete(card));
    CHECK(catalog.record_valid_driving(card, 1.0, 1));
    CHECK(catalog.training_complete(card));
    CHECK(!catalog.record_valid_driving(card, -1.0, 100));
    CHECK(!catalog.record_valid_driving(card, 3601.0, 100));
}

TEST_CASE(truck_knowledge_persists_wheel_calibration_and_load_specific_history)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "truck";
    descriptor.forward_gears = 2;
    descriptor.differential_ratio = 3.0f;
    descriptor.forward_ratios = {3.0f, 1.0f};
    const std::size_t card = catalog.upsert(descriptor);

    CHECK(catalog.record_wheel_radius(card, 0.50f, 10));
    CHECK(catalog.record_wheel_radius(card, 0.60f, 10));
    CHECK_NEAR(catalog.cards()[card].calibrated_wheel_radius, 0.55f, 0.0001f);
    CHECK_EQ(catalog.cards()[card].wheel_radius_samples, 20u);

    TruckKnowledgeDescriptor precision_descriptor = descriptor;
    precision_descriptor.identity = "truck-wheel-precision";
    const std::size_t precision_card = catalog.upsert(precision_descriptor);
    CHECK(catalog.record_wheel_radius(precision_card, 0.500001f, 999999));
    CHECK(catalog.record_wheel_radius(precision_card, 0.699999f, 1));
    const double expected_radius =
        (static_cast<double>(0.500001f) * 999999.0 +
         static_cast<double>(0.699999f)) / 1000000.0;
    CHECK_EQ(
        catalog.cards()[precision_card].calibrated_wheel_radius,
        static_cast<float>(expected_radius));

    CHECK(catalog.begin_job(card, 12000.0f));
    CHECK(catalog.record_job(card, 12000.0f, 0.20f, 4));
    CHECK(catalog.record_job(card, 12000.0f, 0.10f, 4));
    CHECK_EQ(TruckKnowledgeCatalog::load_band(12000.0f), 1u);
    CHECK_EQ(catalog.cards()[card].load_history[1].jobs, 1u);
    CHECK_EQ(catalog.cards()[card].load_history[1].observations, 8u);
    CHECK_NEAR(catalog.cards()[card].load_history[1].average_speed_loss, 0.15f, 0.0001f);
    CHECK(catalog.begin_job(card, 30000.0f)); // A job can finish with no learning samples.

    CHECK(catalog.record_gear_observation(
        card, 2, 12000.0f, 0.40f, 1250.0f, 20.0f, 0.60f, 3.0f));
    CHECK(catalog.record_gear_observation(
        card, 2, 12000.0f, 0.60f, 1350.0f, 22.0f, 0.70f, 4.0f));
    CHECK(catalog.record_gear_observation(
        card, 2, 12000.0f, -0.20f, 1100.0f, 18.0f, 0.30f, -3.0f));
    CHECK(!catalog.record_gear_observation(
        card, 3, 12000.0f, 0.40f, 1250.0f, 20.0f, 0.60f, 3.0f));
    CHECK_EQ(catalog.total_gear_observations(card), 3u);
    CHECK_EQ(catalog.cards()[card].gear_performance[1][1][2].samples, 2u);
    CHECK_NEAR(
        catalog.cards()[card].gear_performance[1][1][2].average_acceleration_mps2,
        0.50f, 0.0001f);
    CHECK_EQ(catalog.cards()[card].gear_performance[1][1][0].samples, 1u);

    TruckKnowledgeDescriptor second_descriptor = descriptor;
    second_descriptor.forward_ratios[1] = 0.98f;
    const std::size_t second_card = catalog.upsert(second_descriptor);
    CHECK(second_card != card);
    CHECK(catalog.begin_job(second_card, 48000.0f));
    CHECK(catalog.record_job(second_card, 48000.0f, 0.30f, 2));

    std::stringstream serialized;
    CHECK(catalog.save_to_stream(serialized));
    TruckKnowledgeCatalog restored;
    const bool restored_ok = restored.load_from_stream(serialized);
    CHECK(restored_ok);
    if (restored_ok && restored.cards().size() == 2u)
    {
        CHECK_NEAR(restored.cards()[0].calibrated_wheel_radius, 0.55f, 0.0001f);
        CHECK_EQ(restored.cards()[0].wheel_radius_samples, 20u);
        CHECK_EQ(restored.cards()[0].load_history[1].jobs, 1u);
        CHECK_EQ(restored.cards()[0].load_history[1].observations, 8u);
        CHECK_EQ(restored.cards()[0].load_history[3].jobs, 1u);
        CHECK_EQ(restored.cards()[0].load_history[3].observations, 0u);
        CHECK_EQ(restored.cards()[1].load_history[5].jobs, 1u);
        CHECK_EQ(restored.cards()[1].load_history[5].observations, 2u);
        CHECK_EQ(restored.total_gear_observations(0), 3u);
        CHECK_EQ(restored.cards()[0].gear_performance[1][1][2].samples, 2u);
        CHECK_EQ(restored.cards()[0].gear_performance[1][1][2].quality_samples, 2u);
        CHECK_NEAR(
            restored.cards()[0].gear_performance[1][1][2].average_acceleration_mps2,
            0.50f, 0.0001f);
        CHECK_NEAR(
            restored.cards()[0].gear_performance[1][1][2].quality_mean_acceleration_mps2,
            0.50f, 0.0001f);
        CHECK_EQ(restored.cards()[0].gear_performance[1][1][0].samples, 1u);
    }
}

TEST_CASE(truck_knowledge_rejects_isolated_acceleration_spikes_and_tracks_quality)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "quality-truck";
    descriptor.forward_gears = 3;
    descriptor.differential_ratio = 3.0f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {3.0f, 2.0f, 1.4f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());

    for (int i = 0; i < 8; ++i)
        CHECK(catalog.record_gear_observation(
            card, 2, 20000.0f, 0.50f + 0.01f * static_cast<float>(i % 2),
            1200.0f, 20.0f, 0.70f, 3.0f));

    const auto& before = catalog.cards()[card].gear_performance[1][2][2];
    CHECK_EQ(before.samples, 8u);
    CHECK_EQ(before.quality_samples, 8u);
    CHECK(!catalog.record_gear_observation(
        card, 2, 20000.0f, 4.0f, 1200.0f, 20.0f, 0.70f, 3.0f));
    CHECK(!catalog.record_gear_observation(
        card, 2, 20000.0f, 0.50f, 2450.0f, 20.0f, 0.70f, 3.0f));
    CHECK(catalog.record_gear_observation(
        card, 2, 20000.0f, 0.52f, 1200.0f, 20.0f, 0.70f, 3.0f));

    const auto& after = catalog.cards()[card].gear_performance[1][2][2];
    CHECK_EQ(after.samples, 9u);
    CHECK_EQ(after.quality_samples, 9u);
    CHECK(after.acceleration_variance >= 0.0f);
    CHECK(after.acceleration_variance < 0.05f);
}

TEST_CASE(truck_knowledge_learned_shift_adjustments_match_truck_load_grade_and_rpm)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "condition-aware-truck";
    descriptor.forward_gears = 3;
    descriptor.differential_ratio = 3.0f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {3.0f, 2.0f, 1.4f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());

    // Record a repeatable profile: gear 1 pulls better than gear 2, while
    // gear 3 performs materially worse under this exact cargo/grade context.
    for (int i = 0; i < 20; ++i)
    {
        CHECK(catalog.record_gear_observation(
            card, 1, 20000.0f, 0.95f, 1500.0f, 20.0f, 0.70f, 3.0f));
        CHECK(catalog.record_gear_observation(
            card, 2, 20000.0f, 0.60f, 1200.0f, 20.0f, 0.70f, 3.0f));
        CHECK(catalog.record_gear_observation(
            card, 3, 20000.0f, 0.20f, 1000.0f, 20.0f, 0.70f, 3.0f));
    }

    const TruckGearShiftAdjustment learned =
        catalog.estimate_shift_adjustment(
            card, 2, 20000.0f, 3.0f, 0.70f, 1200.0f,
            1500.0f, 1000.0f, 0.10f, -0.02f);
    CHECK(learned.upshift_rpm_bias > 0.0f);
    CHECK(learned.upshift_rpm_bias <= 75.0f);
    CHECK(learned.load_downshift_rpm_bias > 0.0f);
    CHECK(learned.load_downshift_rpm_bias <= 100.0f);
    CHECK(learned.upshift_confidence >= 0.35f);
    CHECK(learned.downshift_confidence >= 0.35f);
    CHECK_EQ(learned.upshift_samples, 20u);
    CHECK_EQ(learned.downshift_samples, 20u);

    // First gear has no lower-gear comparison, but may still learn the
    // 1 -> 2 upshift from its own and second-gear observations.
    const TruckGearShiftAdjustment first_gear =
        catalog.estimate_shift_adjustment(
            card, 1, 20000.0f, 3.0f, 0.70f, 1500.0f,
            0.0f, 1200.0f, 0.80f, 0.02f);
    CHECK(first_gear.upshift_rpm_bias > 0.0f);
    CHECK_NEAR(first_gear.load_downshift_rpm_bias, 0.0f, 0.001f);

    // Different cargo band, slope direction, throttle demand or landing RPM
    // must not reuse this profile as though it described the current situation.
    const TruckGearShiftAdjustment wrong_load =
        catalog.estimate_shift_adjustment(
            card, 2, 30000.0f, 3.0f, 0.70f, 1200.0f,
            1500.0f, 1000.0f, 0.10f, -0.02f);
    CHECK_NEAR(wrong_load.upshift_rpm_bias, 0.0f, 0.001f);
    CHECK_NEAR(wrong_load.load_downshift_rpm_bias, 0.0f, 0.001f);

    const TruckGearShiftAdjustment wrong_grade =
        catalog.estimate_shift_adjustment(
            card, 2, 20000.0f, -3.0f, 0.70f, 1200.0f,
            1500.0f, 1000.0f, 0.10f, -0.02f);
    CHECK_NEAR(wrong_grade.upshift_rpm_bias, 0.0f, 0.001f);

    const TruckGearShiftAdjustment wrong_throttle =
        catalog.estimate_shift_adjustment(
            card, 2, 20000.0f, 3.0f, 0.20f, 1200.0f,
            1500.0f, 1000.0f, 0.10f, -0.02f);
    CHECK_NEAR(wrong_throttle.upshift_rpm_bias, 0.0f, 0.001f);

    const TruckGearShiftAdjustment wrong_landing =
        catalog.estimate_shift_adjustment(
            card, 2, 20000.0f, 3.0f, 0.70f, 1200.0f,
            1500.0f, 1500.0f, 0.10f, -0.02f);
    CHECK_NEAR(wrong_landing.upshift_rpm_bias, 0.0f, 0.001f);
}

TEST_CASE(truck_knowledge_persists_passive_shift_quality_by_purpose_and_gear_pair)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "shift-quality-persistence";
    descriptor.forward_gears = 4;
    descriptor.differential_ratio = 3.10f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {4.0f, 2.8f, 1.8f, 1.2f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());

    ShiftQualityEvaluator::CompletedScore good;
    good.purpose = ShiftPurpose::cruise_economy;
    good.from_gear = 3;
    good.to_gear = 4;
    good.score = 100.0f;
    good.minimum_rpm = 1050.0f;
    good.peak_rpm = 1450.0f;
    good.net_speed_change_mps = 0.20f;
    good.rpm_limit = 2300.0f;
    good.grade_percent = 1.5f;
    good.cargo_mass_kg = 18000.0f;
    CHECK(catalog.record_shift_quality(card, good));

    ShiftQualityEvaluator::CompletedScore poor = good;
    poor.score = 45.0f;
    poor.minimum_rpm = 700.0f;
    poor.peak_rpm = 2200.0f;
    poor.net_speed_change_mps = -0.40f;
    poor.low_rpm = true;
    poor.high_rpm = true;
    poor.speed_loss = true;
    poor.weak_acceleration = true;
    poor.quick_reversal = true;
    CHECK(catalog.record_shift_quality(card, poor));

    // The same gear pair under another purpose is a separate decision bucket.
    ShiftQualityEvaluator::CompletedScore load = good;
    load.purpose = ShiftPurpose::load_downshift;
    load.from_gear = 4;
    load.to_gear = 3;
    CHECK(catalog.record_shift_quality(card, load));

    const auto& summaries = catalog.cards()[card].shift_quality;
    CHECK_EQ(summaries.size(), 2u);
    const auto& cruise = summaries[0];
    CHECK_EQ(cruise.completed, 2u);
    CHECK_EQ(cruise.poor, 1u);
    CHECK_EQ(cruise.low_rpm, 1u);
    CHECK_EQ(cruise.high_rpm, 1u);
    CHECK_EQ(cruise.speed_loss, 1u);
    CHECK_EQ(cruise.weak_acceleration, 1u);
    CHECK_EQ(cruise.quick_reversals, 1u);
    CHECK_NEAR(cruise.average_score, 72.5, 1.0e-12);
    CHECK(cruise.score_m2 > 0.0);
    CHECK_NEAR(cruise.average_grade_percent, 1.5, 1.0e-12);
    CHECK_NEAR(cruise.average_cargo_mass_kg, 18000.0, 1.0e-12);

    std::stringstream serialized;
    CHECK(catalog.save_to_stream(serialized));
    CHECK(serialized.str().find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);

    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(serialized));
    CHECK_EQ(restored.cards().size(), 1u);
    CHECK_EQ(restored.cards()[0].shift_quality.size(), 2u);
    const auto& restored_cruise = restored.cards()[0].shift_quality[0];
    CHECK_EQ(restored_cruise.purpose, ShiftPurpose::cruise_economy);
    CHECK_EQ(restored_cruise.from_gear, 3);
    CHECK_EQ(restored_cruise.to_gear, 4);
    CHECK_EQ(restored_cruise.completed, 2u);
    CHECK_EQ(restored_cruise.poor, 1u);
    CHECK_NEAR(restored_cruise.average_score, 72.5, 1.0e-12);
    CHECK_NEAR(restored_cruise.score_m2, cruise.score_m2, 1.0e-12);

    // A malformed QUALITY row is rejected independently without dropping
    // the card or the other valid purpose/gear summary.
    std::string malformed_quality = serialized.str();
    const std::size_t quality_row = malformed_quality.find("QUALITY ");
    CHECK(quality_row != std::string::npos);
    if (quality_row != std::string::npos)
    {
        const std::size_t average_score = malformed_quality.find("72.5", quality_row);
        CHECK(average_score != std::string::npos);
        if (average_score != std::string::npos)
            malformed_quality.replace(average_score, 4, "101");
        std::istringstream input(malformed_quality);
        TruckKnowledgeCatalog recovered;
        CHECK(recovered.load_from_stream(input));
        CHECK_EQ(recovered.cards().size(), 1u);
        CHECK_EQ(recovered.cards()[0].shift_quality.size(), 1u);
        CHECK_EQ(recovered.last_load_report().rejected_records, 1u);
    }

    ShiftQualityEvaluator::CompletedScore invalid = good;
    invalid.from_gear = 8;
    CHECK(!catalog.record_shift_quality(card, invalid));
    invalid = good;
    invalid.score = 101.0f;
    CHECK(!catalog.record_shift_quality(card, invalid));
    invalid = good;
    invalid.purpose = ShiftPurpose::restore;
    CHECK(!catalog.record_shift_quality(card, invalid));
}



TEST_CASE(truck_knowledge_uses_confident_cruise_shift_quality_for_bounded_rpm_guidance)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "quality-guidance";
    descriptor.forward_gears = 4;
    descriptor.differential_ratio = 3.10f;
    descriptor.rpm_limit = 2300.0f;
    descriptor.forward_ratios = {4.0f, 2.8f, 1.8f, 1.2f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(card != TruckKnowledgeCatalog::invalid_index());

    ShiftQualityEvaluator::CompletedScore good;
    good.purpose = ShiftPurpose::cruise_economy;
    good.from_gear = 2;
    good.to_gear = 3;
    good.score = 96.0f;
    good.minimum_rpm = 1050.0f;
    good.peak_rpm = 1500.0f;
    good.net_speed_change_mps = 0.20f;
    good.rpm_limit = 2300.0f;
    good.grade_percent = 1.0f;
    good.cargo_mass_kg = 18000.0f;
    for (int i = 0; i < 7; ++i) CHECK(catalog.record_shift_quality(card, good));

    bool qualified = false;
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 1.0f, 18000.0f, &qualified), 0.0f, 0.001f);
    CHECK(!qualified);
    CHECK(catalog.record_shift_quality(card, good));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 1.0f, 18000.0f, &qualified), -5.0f, 0.001f);
    CHECK(qualified);
    // Grade detection disabled maps current conditions into the neutral 0% band.
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 0.0f, 18000.0f, &qualified), -5.0f, 0.001f);
    CHECK(qualified);
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 5.0f, 18000.0f, &qualified), 0.0f, 0.001f);
    CHECK(!qualified);
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 1.0f, 45000.0f, &qualified), 0.0f, 0.001f);
    CHECK(!qualified);
    for (int i = 0; i < 8; ++i) CHECK(catalog.record_shift_quality(card, good));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 1.0f, 18000.0f, &qualified), -10.0f, 0.001f);
    for (int i = 0; i < 16; ++i) CHECK(catalog.record_shift_quality(card, good));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 1.0f, 18000.0f, &qualified), -15.0f, 0.001f);

    ShiftQualityEvaluator::CompletedScore poor = good;
    poor.from_gear = 3; poor.to_gear = 4; poor.score = 45.0f;
    poor.minimum_rpm = 700.0f; poor.peak_rpm = 2200.0f;
    poor.net_speed_change_mps = -0.40f;
    poor.low_rpm = true; poor.speed_loss = true; poor.weak_acceleration = true;
    for (int i = 0; i < 8; ++i) CHECK(catalog.record_shift_quality(card, poor));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 3, 4, 1.0f, 18000.0f, &qualified), 10.0f, 0.001f);
    CHECK(qualified);
    for (int i = 0; i < 8; ++i) CHECK(catalog.record_shift_quality(card, poor));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 3, 4, 1.0f, 18000.0f, &qualified), 15.0f, 0.001f);
    for (int i = 0; i < 16; ++i) CHECK(catalog.record_shift_quality(card, poor));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 3, 4, 1.0f, 18000.0f, &qualified), 25.0f, 0.001f);

    // A sustained run of clean outcomes reduces a previously poor aggregate;
    // the recommendation rolls back instead of remaining latched at +25 RPM.
    ShiftQualityEvaluator::CompletedScore recovery = good;
    recovery.from_gear = 3;
    recovery.to_gear = 4;
    for (int i = 0; i < 64; ++i) CHECK(catalog.record_shift_quality(card, recovery));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 3, 4, 1.0f, 18000.0f, &qualified), 0.0f, 0.001f);
    CHECK(qualified);

    // Mixed-quality outcomes with high score variance are not trusted, even
    // when the aggregate sample count is high enough.
    ShiftQualityEvaluator::CompletedScore mixed = good;
    mixed.from_gear = 1;
    mixed.to_gear = 2;
    for (int i = 0; i < 4; ++i) CHECK(catalog.record_shift_quality(card, mixed));
    ShiftQualityEvaluator::CompletedScore mixed_poor = mixed;
    mixed_poor.score = 20.0f;
    mixed_poor.low_rpm = true;
    for (int i = 0; i < 4; ++i) CHECK(catalog.record_shift_quality(card, mixed_poor));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 1, 2, 1.0f, 18000.0f, &qualified), 0.0f, 0.001f);
    CHECK(qualified);

    // Load-downshift evidence must never tune a cruise upshift.
    poor.purpose = ShiftPurpose::load_downshift;
    poor.from_gear = 2; poor.to_gear = 3;
    for (int i = 0; i < 12; ++i) CHECK(catalog.record_shift_quality(card, poor));
    CHECK_NEAR(catalog.cruise_quality_rpm_nudge(card, 2, 3, 1.0f, 18000.0f, &qualified), -15.0f, 0.001f);
    CHECK(qualified);
}


TEST_CASE(truck_knowledge_v2_gear_profiles_migrate_without_untrusted_quality_data)
{
    std::istringstream legacy(
        "ECODRIVE_TRUCK_KNOWLEDGE 2\n"
        "CARD \"legacy-v2\" \"\" \"\" 2 3.0 2300 0 0 300 30 1 1700000000 2 3.0 1.0\n"
        "GEAR 0 2 1 2 20 0.5 1200 20 0.7 3.0\n");
    TruckKnowledgeCatalog catalog;
    CHECK(catalog.load_from_stream(legacy));
    CHECK_EQ(catalog.total_gear_observations(0), 20u);
    CHECK_EQ(catalog.cards()[0].gear_performance[1][1][2].quality_samples, 0u);

    std::stringstream migrated;
    CHECK(catalog.save_to_stream(migrated));
    CHECK(migrated.str().find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);

    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(migrated));
    CHECK_EQ(restored.total_gear_observations(0), 20u);
    CHECK_EQ(restored.cards()[0].gear_performance[1][1][2].quality_samples, 0u);
}

TEST_CASE(truck_knowledge_v1_profiles_migrate_without_losing_existing_card_data)
{
    std::stringstream legacy;
    legacy << "ECODRIVE_TRUCK_KNOWLEDGE 1\n"
           << "CARD \"legacy\" \"\" \"\" 2 3.0 2300 0 0 0 30 0 0 2 3.0 1.0\n";
    TruckKnowledgeCatalog catalog;
    const bool loaded = catalog.load_from_stream(legacy);
    CHECK(loaded);
    if (loaded && catalog.cards().size() == 1u)
    {
        CHECK_EQ(catalog.cards()[0].accepted_observations, 0u);
        CHECK_EQ(catalog.total_gear_observations(0), 0u);
        std::stringstream migrated;
        CHECK(catalog.save_to_stream(migrated));
        CHECK(migrated.str().find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);
    }
}

TEST_CASE(truck_knowledge_rejects_corrupt_catalog_without_destroying_existing_cards)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "existing";
    descriptor.forward_gears = 1;
    descriptor.differential_ratio = 3.0f;
    descriptor.forward_ratios = {3.0f};
    catalog.upsert(descriptor);

    std::stringstream corrupt;
    corrupt << "ECODRIVE_TRUCK_KNOWLEDGE 1\n"
            << "CARD \"bad\" \"\" \"\" 2 3.0 2300 0 0 0 0 0 3.0\n";
    CHECK(!catalog.load_from_stream(corrupt));
    CHECK_EQ(catalog.cards().size(), 1u);
    CHECK_EQ(catalog.cards()[0].descriptor.identity, std::string("existing"));
}


TEST_CASE(truck_knowledge_recovers_valid_cards_and_skips_orphaned_dependent_rows)
{
    std::istringstream input(
        "ECODRIVE_TRUCK_KNOWLEDGE 2\n"
        "CARD \"broken-first\" \"\" \"\" 0 3.0 2300 0 0 0 0 0 0 0\n"
        "CARD \"first\" \"Volvo\" \"FH\" 2 3.0 2300 0 0 300 10 0 1700000000 2 3.0 1.0\n"
        "JOB 1 1 3 2 0.12\n"
        "GEAR 1 2 1 2 4 0.5 1200 20 0.6 3.0\n"
        "CARD \"broken-middle\" \"\" \"\" 2 3.0 2300 0 0 0 0 0 0 2 3.0\n"
        "JOB 2 2 1 1 0.2\n"
        "GEAR 2 1 2 0 5 0.5 1200 20 0.5 2.0\n"
        "CARD \"second\" \"Scania\" \"R\" 2 3.2 2400 0 0 120 4 1 1700000100 2 3.2 1.1\n"
        "JOB 3 5 1 0 0\n"
        "GEAR 3 1 0 1 10 -0.2 1100 15 0.3 -2.0\n"
        "CARD \"first\" \"Volvo\" \"FH\" 2 3.0 2300 0 0 300 10 0 1700000000 2 3.0 1.0\n"
        "JOB 4 1 1 1 0.15\n"
        "GEAR 4 1 1 0 1 0.5 1200 20 0.5 2.0\n"
        "JOB 99 0 1 1 0.1\n"
        "JOB 1 1 4 2 0.15\n"
        "FUTURE 1 2 3\n"
        "GEAR 3 2\n");

    TruckKnowledgeCatalog catalog;
    CHECK(catalog.load_from_stream(input));
    CHECK_EQ(catalog.cards().size(), 2u);
    CHECK_EQ(catalog.cards()[0].descriptor.identity, std::string("first"));
    CHECK_EQ(catalog.cards()[1].descriptor.identity, std::string("second"));
    CHECK_EQ(catalog.cards()[0].load_history[1].jobs, 3u);
    CHECK_EQ(catalog.cards()[0].load_history[1].observations, 2u);
    CHECK_NEAR(
        catalog.cards()[0].load_history[1].average_speed_loss, 0.12f, 0.0001f);
    CHECK_EQ(catalog.total_gear_observations(0), 4u);
    CHECK_EQ(catalog.cards()[0].gear_performance[1][1][2].samples, 4u);
    CHECK_EQ(catalog.cards()[1].load_history[5].jobs, 1u);
    CHECK_EQ(catalog.total_gear_observations(1), 10u);

    const auto& report = catalog.last_load_report();
    CHECK(report.header_valid);
    CHECK_EQ(report.rows_seen, 17u);
    CHECK_EQ(report.retained_records, 6u);
    CHECK_EQ(report.rejected_records, 11u);
    CHECK_EQ(report.skipped_dependent_records, 5u);
    CHECK(report.needs_sanitization());

    // Saving a recovered catalogue compacts the surviving cards and rewrites
    // all dependent row indices; a second load must preserve both cards.
    std::stringstream sanitized;
    CHECK(catalog.save_to_stream(sanitized));
    CHECK(sanitized.str().find("JOB 1 5 1 0 0") != std::string::npos);
    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(sanitized));
    CHECK_EQ(restored.cards().size(), 2u);
    CHECK_EQ(restored.cards()[0].load_history[1].jobs, 3u);
    CHECK_EQ(restored.cards()[1].load_history[5].jobs, 1u);
    CHECK_EQ(restored.total_gear_observations(0), 4u);
    CHECK_EQ(restored.total_gear_observations(1), 10u);
    CHECK_EQ(restored.last_load_report().rejected_records, 0u);
}

TEST_CASE(truck_knowledge_all_invalid_rows_preserve_existing_catalogue)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "existing";
    descriptor.forward_gears = 1;
    descriptor.differential_ratio = 3.0f;
    descriptor.forward_ratios = {3.0f};
    CHECK(catalog.upsert(descriptor) != TruckKnowledgeCatalog::invalid_index());

    std::istringstream invalid_header(
        "ECODRIVE_TRUCK_KNOWLEDGE 99\n");
    CHECK(!catalog.load_from_stream(invalid_header));
    CHECK(!catalog.last_load_report().header_valid);
    CHECK_EQ(catalog.cards().size(), 1u);

    std::istringstream all_invalid(
        "ECODRIVE_TRUCK_KNOWLEDGE 2\n"
        "CARD \"broken\" \"\" \"\" 0 3.0 2300 0 0 0 0 0 0 0\n"
        "UNKNOWN 1 2 3\n");
    CHECK(!catalog.load_from_stream(all_invalid));
    CHECK_EQ(catalog.cards().size(), 1u);
    CHECK_EQ(catalog.cards()[0].descriptor.identity, std::string("existing"));
    CHECK_EQ(catalog.last_load_report().retained_records, 0u);
    CHECK_EQ(catalog.last_load_report().rejected_records, 2u);
}

TEST_CASE(adaptive_learner_reports_total_observations_without_losing_session_history)
{
    AdaptiveLearner learner;
    CHECK_EQ(learner.total_observations(), 0u);
    const auto logger = [](const char*) {};
    learner.start_observation(2, 3, 20.0f, 0.2f, 0.0f);
    learner.finish_observation(19.9f, 1400.0f, false, false, logger);
    learner.start_observation(2, 3, 20.0f, 0.2f, 0.0f);
    learner.finish_observation(19.8f, 1450.0f, false, false, logger);
    CHECK_EQ(learner.total_observations(), 2u);
    CHECK(learner.has_data());
    learner.cancel_observation();
    CHECK_EQ(learner.total_observations(), 2u);
}


TEST_CASE(adaptive_learning_warmup_collects_data_without_using_it_for_recommendations)
{
    AdaptiveLearner learner;
    const auto logger = [](const char*) {};
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(2, 3, 20.0f, 0.2f, 0.0f);
        learner.finish_observation(19.5f, 1400.0f, false, false, logger);
    }

    const float learned_floor =
        learner.calculate_cruise_rpm_floor(2, 0.0f, 0.2f, 1000.0f);
    CHECK(learned_floor > 1000.0f);

    learner.set_recommendations_enabled(false);
    CHECK_NEAR(
        learner.calculate_cruise_rpm_floor(2, 0.0f, 0.2f, 1000.0f),
        1000.0f, 0.001f);
    CHECK_EQ(learner.total_observations(), 5u);

    learner.set_recommendations_enabled(true);
    CHECK_NEAR(
        learner.calculate_cruise_rpm_floor(2, 0.0f, 0.2f, 1000.0f),
        learned_floor, 0.001f);
}


TEST_CASE(truck_knowledge_preserves_incomplete_ratio_metadata_without_unsafe_reuse)
{
    TruckKnowledgeDescriptor unknown_diff;
    unknown_diff.identity = "truck-without-diff";
    unknown_diff.forward_gears = 3;
    unknown_diff.differential_ratio = 0.0f;
    unknown_diff.forward_ratios = {3.0f, 2.0f, 1.0f};
    CHECK(TruckKnowledgeCatalog::valid_descriptor(unknown_diff));
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(unknown_diff, unknown_diff),
        TruckKnowledgeMatch::exact);
    TruckKnowledgeDescriptor no_geometry = unknown_diff;
    no_geometry.forward_ratios.clear();
    CHECK(!TruckKnowledgeCatalog::valid_descriptor(no_geometry));
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(no_geometry, no_geometry),
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor incomplete;
    incomplete.identity = "truck";
    incomplete.forward_gears = 3;
    incomplete.differential_ratio = 3.0f;
    incomplete.forward_ratios = {3.0f, 0.0f, 1.0f};
    CHECK(TruckKnowledgeCatalog::valid_descriptor(incomplete));
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(incomplete, incomplete),
        TruckKnowledgeMatch::exact);

    TruckKnowledgeDescriptor changed_diff = incomplete;
    changed_diff.differential_ratio = 3.03f;
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(incomplete, changed_diff),
        TruckKnowledgeMatch::none);

    TruckKnowledgeDescriptor different_missing_pattern = incomplete;
    different_missing_pattern.forward_ratios = {3.0f, 2.0f};
    CHECK_EQ(
        TruckKnowledgeCatalog::compare(
            incomplete, different_missing_pattern),
        TruckKnowledgeMatch::none);

    TruckKnowledgeCatalog catalog;
    const std::size_t index = catalog.upsert(incomplete);
    CHECK(index != TruckKnowledgeCatalog::invalid_index());
    std::stringstream serialized;
    CHECK(catalog.save_to_stream(serialized));
    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(serialized));
    CHECK_EQ(restored.cards()[0].descriptor.forward_ratios.size(), 3u);
    CHECK_NEAR(restored.cards()[0].descriptor.forward_ratios[1], 0.0f, 0.0f);
}


TEST_CASE(adaptive_observations_keep_the_job_cargo_mass_for_load_history)
{
    AdaptiveLearner learner;
    const auto logger = [](const char*) {};
    learner.start_observation(4, 5, 30.0f, 0.3f, 0.0f, 28000.0f);
    learner.finish_observation(29.7f, 1500.0f, false, false, logger);

    const auto completed = learner.take_completed_observations();
    CHECK_EQ(completed.size(), 1u);
    CHECK_NEAR(completed[0].cargo_mass_kg, 28000.0f, 0.001f);
    CHECK_NEAR(completed[0].speed_loss, 0.3f, 0.001f);
    CHECK(learner.take_completed_observations().empty());
}


TEST_CASE(truck_recommendation_gate_preserves_warmup_across_restarts)
{
    CHECK(!should_enable_truck_recommendations(
        TruckKnowledgeMatch::exact, true, false));
    CHECK(!should_enable_truck_recommendations(
        TruckKnowledgeMatch::exact, false, false));
    CHECK(should_enable_truck_recommendations(
        TruckKnowledgeMatch::exact, true, true));
    CHECK(should_enable_truck_recommendations(
        TruckKnowledgeMatch::none, true, false));
    CHECK(!should_enable_truck_recommendations(
        TruckKnowledgeMatch::similar, false, false));
}


TEST_CASE(truck_card_preserves_established_profile_warmup_exemption)
{
    TruckKnowledgeCatalog catalog;
    TruckKnowledgeDescriptor descriptor;
    descriptor.identity = "legacy-exact";
    descriptor.forward_gears = 2;
    descriptor.differential_ratio = 3.0f;
    descriptor.forward_ratios = {3.0f, 1.0f};
    const std::size_t card = catalog.upsert(descriptor);
    CHECK(!catalog.training_complete(card));

    catalog.cards()[card].warmup_complete = true;
    CHECK(catalog.training_complete(card));

    std::stringstream serialized;
    CHECK(catalog.save_to_stream(serialized));
    TruckKnowledgeCatalog restored;
    CHECK(restored.load_from_stream(serialized));
    CHECK(restored.training_complete(0));
    CHECK(restored.cards()[0].warmup_complete);
}


TEST_CASE(adaptive_learning_captures_shift_context_acknowledgement_and_post_shift_response)
{
    AdaptiveLearner learner;
    const auto logger = [](const char*) {};
    AdaptiveLearner::ShiftContext context;
    context.rpm_before = 1180.0f;
    context.grade_percent = 3.5f;
    context.cruise_target_mps = 25.0f;
    context.retarder_level = 2;
    context.motor_brake_active = true;

    learner.start_observation(5, 6, 25.0f, 0.42f, -0.02f, 18000.0f, context);
    learner.mark_shift_acknowledged(4.0f);
    // One target-gear sample seeds the baseline and does not count toward
    // the two-second observation interval.
    for (int i = 0; i < 121; ++i)
    {
        const float speed = 25.0f + static_cast<float>(i + 1) * 0.001f;
        const float rpm = 1320.0f + static_cast<float>(i % 7) * 5.0f;
        learner.on_speed_update(speed, rpm, 6, false, logger);
    }

    const auto& learned = learner.learning_for(5, 6, 0.42f, -0.02f);
    CHECK_EQ(learned.attempts, 1u);
    CHECK_NEAR(learned.average_rpm_before, 1180.0f, 0.001f);
    CHECK_NEAR(learned.average_start_speed, 25.0f, 0.001f);
    CHECK_NEAR(learned.average_throttle, 0.42f, 0.001f);
    CHECK_NEAR(learned.average_cargo_mass_kg, 18000.0f, 0.001f);
    CHECK_NEAR(learned.average_grade_percent, 3.5f, 0.001f);
    CHECK_NEAR(learned.average_cruise_target_mps, 25.0f, 0.001f);
    CHECK_NEAR(learned.average_retarder_level, 2.0f, 0.001f);
    CHECK_NEAR(learned.average_motor_brake_active, 1.0f, 0.001f);
    CHECK_NEAR(learned.average_motor_brake_active, 1.0f, 0.001f);
    CHECK_NEAR(learned.average_shift_ack_updates, 4.0f, 0.001f);
    CHECK_NEAR(learned.average_post_speed_delta, 0.001f, 0.0001f);
    CHECK(learned.minimum_rpm_after >= 1320.0f);
    CHECK(learned.peak_rpm_after >= 1350.0f);

    std::stringstream saved;
    CHECK(learner.save_to_stream(saved));
    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(saved));
    const auto& round_trip = restored.learning_for(5, 6, 0.42f, -0.02f);
    CHECK_EQ(round_trip.attempts, 1u);
    CHECK_NEAR(round_trip.average_grade_percent, 3.5f, 0.001f);
    CHECK_NEAR(round_trip.average_cargo_mass_kg, 18000.0f, 0.001f);
    CHECK_NEAR(round_trip.average_shift_ack_updates, 4.0f, 0.001f);
    CHECK_NEAR(round_trip.peak_rpm_after, learned.peak_rpm_after, 0.001f);
}

TEST_CASE(adaptive_learning_loads_legacy_v1_profiles_with_empty_context)
{
    std::stringstream legacy;
    legacy << "ECODRIVE_LEARNING 1\n";
    legacy << "424 2 1 0.12 1450\n";
    AdaptiveLearner learner;
    CHECK(learner.load_from_stream(legacy));
    CHECK(learner.has_data());
    CHECK_EQ(learner.total_observations(), 2u);
    CHECK_NEAR(learner.confidence_at(1, 2, 0.2f, 0.0f, 2000000000ull),
               0.125f, 0.001f);
}


TEST_CASE(adaptive_learning_tracks_unacknowledged_cruise_shifts_separately)
{
    AdaptiveLearner learner;
    learner.start_observation(4, 5, 22.0f, 0.3f, 0.0f, 12000.0f);
    learner.record_shift_acknowledgement_failure();
    learner.cancel_observation();
    const auto& value = learner.learning_for(4, 5, 0.3f, 0.0f);
    CHECK_EQ(value.attempts, 0u);
    CHECK_EQ(value.acknowledgement_failures, 1u);

    std::stringstream saved;
    CHECK(learner.save_to_stream(saved));
    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(saved));
    CHECK(restored.has_data());
    CHECK_EQ(restored.learning_for(4, 5, 0.3f, 0.0f).acknowledgement_failures, 1u);
}


TEST_CASE(adaptive_learning_rejects_invalid_context_and_over_limit_intermediate_rpm)
{
    AdaptiveLearner learner;
    AdaptiveLearner::ShiftContext invalid;
    invalid.grade_percent = std::numeric_limits<float>::quiet_NaN();
    learner.start_observation(2, 3, 20.0f, 0.3f, 0.0f, 5000.0f, invalid);
    CHECK(!learner.is_observation_pending());

    learner.start_observation(2, 3, 20.0f, 0.3f, 0.0f, 5000.0f);
    learner.mark_shift_acknowledged(1.0f);
    learner.on_speed_update(20.0f, 2400.0f, 3, false, {}, 1.0f, 2300.0f);
    CHECK(!learner.is_observation_pending());
    CHECK_EQ(learner.total_observations(), 0u);
}


TEST_CASE(adaptive_learning_borrowed_floor_nudge_is_small_context_matched_and_temporary)
{
    const auto make_prior = [](
        bool successful, float after_rpm = 1300.0f,
        bool single_unsafe_peak = false)
    {
        AdaptiveLearner learner;
        AdaptiveLearner::ShiftContext context;
        context.rpm_before = 1600.0f;
        context.grade_percent = 2.0f;
        context.cruise_target_mps = 22.0f;
        context.brake = 0.0f;
        context.clutch = 0.0f;
        context.retarder_level = 0;
        context.motor_brake_active = false;

        for (int i = 0; i < 5; ++i)
        {
            learner.start_observation(
                5, 6, 20.0f, 0.50f, 0.0f, 20000.0f, context);
            learner.finish_observation(
                successful ? 19.95f : 19.4f,
                single_unsafe_peak && i == 4 ? 2350.0f : after_rpm,
                false, false, {}, 2600.0f);
        }
        return learner;
    };

    AdaptiveLearner successful = make_prior(true);
    const auto& success = successful.learning_for(5, 6, 0.50f, 0.0f);
    CHECK_EQ(success.attempts, 5u);
    CHECK_EQ(success.successful, 5u);
    CHECK(success.confidence >= 0.5f);
    CHECK(success.sample_quality >= 0.5f);
    const std::uint64_t now = success.last_updated_unix_seconds;
    CHECK(now > 0);

    const float lower_floor_nudge =
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, now);
    CHECK(lower_floor_nudge < 0.0f);
    CHECK(lower_floor_nudge >= -25.0f);

    // Every context mismatch is a no-op, not an invitation to blend data.
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 30000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, now),
        0.0f, 0.001f);
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, -2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, now),
        0.0f, 0.001f);
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.80f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, now),
        0.0f, 0.001f);
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 30.0f, 2300.0f,
            0.90f, 0.0f, now),
        0.0f, 0.001f);

    // Local training progressively takes control; completed local warm-up
    // disables the donor completely.
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.50f, now),
        lower_floor_nudge * 0.50f, 0.001f);
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 1.0f, now),
        0.0f, 0.001f);

    // Low-confidence, stale, and weakly matching sources do not influence
    // the destination even if their average result looks favourable.
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.49f, 0.0f, now),
        0.0f, 0.001f);
    CHECK_NEAR(
        successful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, now + 181ull * 24ull * 60ull * 60ull),
        0.0f, 0.001f);

    AdaptiveLearner unsuccessful = make_prior(false);
    const auto& failure = unsuccessful.learning_for(5, 6, 0.50f, 0.0f);
    CHECK_EQ(failure.successful, 0u);
    const float higher_floor_nudge =
        unsuccessful.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, failure.last_updated_unix_seconds);
    CHECK(higher_floor_nudge > 0.0f);
    CHECK(higher_floor_nudge <= 25.0f);

    // A peak above the destination engine limit invalidates the borrowed
    // bucket, even though its average RPM and success rate look safe.
    AdaptiveLearner unsafe_peak = make_prior(true, 2000.0f, true);
    const auto& unsafe = unsafe_peak.learning_for(5, 6, 0.50f, 0.0f);
    CHECK(unsafe.average_rpm_after < 2300.0f);
    CHECK(unsafe.peak_rpm_after > 2300.0f);
    CHECK_NEAR(
        unsafe_peak.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, unsafe.last_updated_unix_seconds),
        0.0f, 0.001f);

    AdaptiveLearner ratio_scaled = make_prior(true, 2200.0f);
    const auto& scaled_evidence =
        ratio_scaled.learning_for(5, 6, 0.50f, 0.0f);
    CHECK(scaled_evidence.average_rpm_after < 2300.0f);
    CHECK(scaled_evidence.peak_rpm_after < 2300.0f);
    CHECK_NEAR(
        ratio_scaled.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, scaled_evidence.last_updated_unix_seconds,
            1.06f),
        0.0f, 0.001f);
    const float unscaled_nudge =
        ratio_scaled.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, scaled_evidence.last_updated_unix_seconds,
            1.0f);
    const float ratio_adjusted_nudge =
        ratio_scaled.calculate_borrowed_cruise_rpm_floor_nudge(
            5, 0.0f, 0.50f, 20000.0f, 2.0f, 22.0f, 2300.0f,
            0.90f, 0.0f, scaled_evidence.last_updated_unix_seconds,
            1.005f);
    CHECK(unscaled_nudge < 0.0f);
    CHECK(ratio_adjusted_nudge < 0.0f);
    CHECK(ratio_adjusted_nudge > unscaled_nudge);
    CHECK(std::fabs(ratio_adjusted_nudge) < std::fabs(unscaled_nudge));
    CHECK(ratio_adjusted_nudge >= -25.0f);
}

TEST_CASE(adaptive_learning_confidence_requires_repeated_stable_evidence_and_decays)
{
    AdaptiveLearner stable;
    for (int i = 0; i < 4; ++i)
    {
        stable.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        stable.finish_observation(39.6f, 1300.0f, false, false, {});
    }
    CHECK(stable.confidence_at(5, 6, 0.8f, -0.02f, 2000000000ull) < 0.5f);
    CHECK_NEAR(
        stable.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        1100.0f, 0.001f);

    stable.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
    stable.finish_observation(39.6f, 1300.0f, false, false, {});
    const auto& stable_learning = stable.learning_for(5, 6, 0.8f, -0.02f);
    CHECK(stable_learning.confidence >= 0.5f);
    CHECK(stable_learning.sample_quality > 0.99f);
    CHECK(stable_learning.last_updated_unix_seconds > 0);
    CHECK_NEAR(
        stable.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        1200.0f, 0.001f);
    CHECK_NEAR(
        stable.confidence_at(
            5, 6, 0.8f, -0.02f,
            stable_learning.last_updated_unix_seconds +
                90ull * 24ull * 60ull * 60ull),
        stable_learning.confidence * 0.5f, 0.001f);

    AdaptiveLearner noisy;
    const float losses[] = {0.0f, 1.0f, 0.0f, 1.0f, 0.0f};
    for (float loss : losses)
    {
        noisy.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        noisy.finish_observation(40.0f - loss, 1300.0f, false, false, {});
    }
    const auto& noisy_learning = noisy.learning_for(5, 6, 0.8f, -0.02f);
    CHECK(noisy_learning.sample_quality < 0.5f);
    CHECK(noisy_learning.confidence < 0.5f);
    CHECK_NEAR(
        noisy.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        1100.0f, 0.001f);
}

TEST_CASE(adaptive_learning_v3_persists_confidence_variance_and_update_time)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(3, 4, 30.0f, 0.5f, 0.0f);
        learner.finish_observation(29.8f, 1400.0f + i * 10.0f, false, false, {});
    }
    const auto before = learner.learning_for(3, 4, 0.5f, 0.0f);
    std::stringstream saved;
    CHECK(learner.save_to_stream(saved));
    CHECK(saved.str().find("ECODRIVE_LEARNING 3") == 0);

    AdaptiveLearner restored;
    CHECK(restored.load_from_stream(saved));
    const auto& after = restored.learning_for(3, 4, 0.5f, 0.0f);
    CHECK_NEAR(after.confidence, before.confidence, 0.0001f);
    CHECK_NEAR(after.sample_quality, before.sample_quality, 0.0001f);
    CHECK_NEAR(after.speed_loss_m2, before.speed_loss_m2, 0.0001f);
    CHECK_NEAR(after.rpm_after_m2, before.rpm_after_m2, 0.0001f);
    CHECK_EQ(after.last_updated_unix_seconds, before.last_updated_unix_seconds);
}


TEST_CASE(adaptive_learning_migrates_v2_context_profiles_to_v3_conservatively)
{
    std::stringstream v2;
    v2 << "ECODRIVE_LEARNING 2\n";
    v2 << "424 5 4 0.1 1400 1300 20 0.2 15000 0 2.5 25 0 0 0 0 3 0.01 1300 1500\n";
    AdaptiveLearner learner;
    CHECK(learner.load_from_stream(v2));
    const auto& value = learner.learning_for(1, 2, 0.2f, 0.0f);
    CHECK_EQ(value.attempts, 5u);
    CHECK_NEAR(value.average_grade_percent, 2.5f, 0.001f);
    CHECK_NEAR(value.average_cargo_mass_kg, 15000.0f, 0.001f);
    CHECK_NEAR(value.sample_quality, 0.5f, 0.001f);
    CHECK_NEAR(value.confidence, 0.3125f, 0.001f);

    std::stringstream migrated;
    CHECK(learner.save_to_stream(migrated));
    CHECK(migrated.str().find("ECODRIVE_LEARNING 3") == 0);
}

TEST_CASE(adaptive_learning_failed_acknowledgements_reduce_confidence)
{
    AdaptiveLearner learner;
    for (int i = 0; i < 5; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.finish_observation(39.6f, 1300.0f, false, false, {});
    }
    const float initial_confidence =
        learner.learning_for(5, 6, 0.8f, -0.02f).confidence;
    for (int i = 0; i < 2; ++i)
    {
        learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
        learner.record_shift_acknowledgement_failure();
        learner.cancel_observation();
    }
    const auto& updated = learner.learning_for(5, 6, 0.8f, -0.02f);
    CHECK(updated.acknowledgement_failures == 2u);
    CHECK(updated.confidence < initial_confidence);
    CHECK(updated.confidence < 0.5f);
    CHECK_NEAR(
        learner.calculate_cruise_rpm_floor(5, -0.02f, 0.8f, 1050.0f),
        1100.0f, 0.001f);
}


TEST_CASE(input_device_gear_burst_validates_steps_and_serializes_clutch_press_gap_and_release)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    InputDevice input;
    input.set_time_source(clock);
    CHECK(!input.request_gear_burst(InputDevice::Command::gear_up, 0));
    CHECK(!input.request_gear_burst(InputDevice::Command::gear_up, 1));
    CHECK(!input.request_gear_burst(InputDevice::Command::gear_up, 5));
    CHECK(!input.request_gear_burst(InputDevice::Command::neutral, 2));

    CHECK(input.request_gear_burst(InputDevice::Command::gear_up, 4));
    CHECK(input.is_clutch_held());
    CHECK(input.gear_burst_active());
    CHECK(!input.gear_commands_idle());
    CHECK_EQ(input.gear_burst_steps_remaining(), 4u);
    CHECK(!input.request_gear_burst(InputDevice::Command::gear_up, 2));
    CHECK(!input.request_command(InputDevice::Command::neutral));
    CHECK(!input.request_priority_gear_step(InputDevice::Command::gear_up));
    CHECK(!input.request_command(InputDevice::Command::cruise_resume));
    CHECK(!input.request_command(InputDevice::Command::gearbox_mode_toggle));
    CHECK(!input.request_command(InputDevice::Command::gear_drive));

    scs_input_event_t event{};
    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 1);
    clock->advance(std::chrono::milliseconds(24));
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_not_found);
    clock->advance(std::chrono::milliseconds(1));
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(input.gear_burst_emitted_press_count(), 1u);
    CHECK_EQ(input.gear_burst_steps_remaining(), 3u);

    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    clock->advance(std::chrono::milliseconds(24));
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_not_found);
    clock->advance(std::chrono::milliseconds(1));
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);

    for (unsigned pulse = 2; pulse < 4; ++pulse)
    {
        clock->advance(std::chrono::milliseconds(25));
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 1);
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 0u);
        CHECK_EQ(event.value_bool.value, 0);
    }

    CHECK(input.gear_burst_pulses_complete());
    CHECK(input.gear_burst_active());
    CHECK_EQ(input.gear_burst_steps_remaining(), 0u);
    CHECK_EQ(input.gear_burst_emitted_press_count(), 4u);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_not_found);

    input.complete_gear_burst();
    CHECK(!input.gear_burst_active());
    CHECK(!input.gear_commands_idle()); // clutch is still burst-owned
    input.set_clutch_hold(false);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(input.gear_commands_idle());
}

TEST_CASE(input_device_gear_down_burst_emits_geardown_pulses_and_preserves_clutch_release)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    InputDevice input;
    input.set_time_source(clock);
    CHECK(input.request_gear_burst(InputDevice::Command::gear_down, 3));
    CHECK(input.is_clutch_held());

    scs_input_event_t event{};
    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS

    for (unsigned pulse = 0; pulse < 3; ++pulse)
    {
        clock->advance(std::chrono::milliseconds(25));
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u); // geardown PRESS
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 1u); // geardown RELEASE
        CHECK_EQ(event.value_bool.value, 0);
    }

    CHECK(input.gear_burst_pulses_complete());
    CHECK_EQ(input.gear_burst_emitted_press_count(), 3u);
    CHECK(input.gear_burst_active());

    input.complete_gear_burst();
    input.set_clutch_hold(false);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch RELEASE
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(input.gear_commands_idle());
}

TEST_CASE(input_device_gear_burst_cancellation_preserves_an_emitted_gear_button_release)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    InputDevice input;
    input.set_time_source(clock);
    CHECK(input.request_gear_burst(InputDevice::Command::gear_up, 3));
    CHECK(input.is_clutch_held());

    scs_input_event_t event{};
    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    clock->advance(std::chrono::milliseconds(25));
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 1);

    input.cancel_gear_command();
    input.set_clutch_hold(false);
    CHECK(!input.gear_burst_active());
    CHECK(!input.gear_commands_idle());
    CHECK_EQ(input.gear_burst_emitted_press_count(), 1u);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(input.gear_commands_idle());
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(input_device_gear_burst_lifecycle_cancellation_clears_future_pulses_but_keeps_release)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    InputDevice input;
    input.set_time_source(clock);
    CHECK(input.request_gear_burst(InputDevice::Command::gear_up, 3));
    CHECK(input.is_clutch_held());

    scs_input_event_t event{};
    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u); // clutch PRESS
    clock->advance(std::chrono::milliseconds(25));
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u); // gear-up PRESS
    CHECK_EQ(event.value_bool.value, 1);

    // Telemetry/input lifecycle reset abandons future burst pulses and desired
    // clutch ownership, while the already delivered button still gets RELEASE.
    input.cancel_pending_commands(false, false);
    CHECK(!input.gear_burst_active());
    CHECK_EQ(input.gear_burst_steps_remaining(), 0u);
    CHECK(!input.is_clutch_held());
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(poll_input(input, event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 4u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK(input.gear_commands_idle());
    CHECK_EQ(poll_input(input, event), SCS_RESULT_not_found);
}

TEST_CASE(input_device_cruise_resume_retry_uses_injected_monotonic_clock)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    InputDevice input;
    input.set_time_source(clock);

    CHECK(input.request_command(InputDevice::Command::cruise_resume));
    scs_input_event_t event{};
    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;

    // The first poll arms the delayed retry. Only the injected monotonic clock
    // can make it eligible; wall-clock scheduling is not involved.
    CHECK_EQ(input.handle_event(&event, first), SCS_RESULT_not_found);
    clock->advance(std::chrono::milliseconds(16));
    CHECK_EQ(input.handle_event(&event, first), SCS_RESULT_not_found);
    clock->advance(std::chrono::milliseconds(1));
    CHECK_EQ(input.handle_event(&event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK(event.value_bool.value != 0);

    // Every emitted press still receives its normal release.
    CHECK_EQ(input.handle_event(&event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 3u);
    CHECK_EQ(event.value_bool.value, 0);
}

TEST_CASE(shifter_automatic_cooldown_uses_injected_monotonic_clock)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    InputDevice input;
    input.set_time_source(clock);
    Shifter shifter;
    shifter.set_time_source(clock);
    CoastingController coasting;
    AdaptiveLearner learner;
    TripTracker tracker;
    Config config;
    config.multi_upshift_enabled = false;
    config.cruise_economy_enabled = false;
    config.load_adaptive_shifting_enabled = false;
    config.grade_detection_enabled = false;
    config.speed_limit_awareness_enabled = false;
    config.automatic_shift_cooldown_ms = 250;
    const PowertrainContext context = standard_powertrain();

    shifter.update_automatic_shifter(
        input, 4, 1230.0f, 15.0f, 0.0f, 0.25f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(input.pending_command(), InputDevice::Command::gear_up);
    CHECK(shifter.last_trace_decision_code() == "shift.accepted.upshift");
    CHECK(shifter.last_trace_skip_rejection_code() == "skip_shift.rejected.disabled");

    scs_input_event_t event{};
    const scs_u32_t first = SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame;
    CHECK_EQ(input.handle_event(&event, first), SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(input.handle_event(&event, first), SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);

    // Telemetry confirms the requested intermediate gear. The next upshift
    // observes the same 250 ms cooldown as production.
    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker,
        quiet_log, 1.0f, 15.0f, context);
    CHECK(!shifter.is_shift_in_progress());
    shifter.on_rpm_tick(100.0f);

    shifter.update_automatic_shifter(
        input, 5, 1230.0f, 16.0f, 0.0f, 0.25f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    clock->advance(std::chrono::milliseconds(249));
    shifter.update_automatic_shifter(
        input, 5, 1230.0f, 16.0f, 0.0f, 0.25f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(!shifter.is_shift_in_progress());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    clock->advance(std::chrono::milliseconds(1));
    shifter.update_automatic_shifter(
        input, 5, 1230.0f, 16.0f, 0.0f, 0.25f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(input.pending_command(), InputDevice::Command::gear_up);
}

TEST_CASE(adaptive_learning_timestamps_use_injected_wall_clock)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    AdaptiveLearner learner;
    learner.set_time_source(clock);

    learner.start_observation(5, 6, 40.0f, 0.50f, -0.02f);
    learner.finish_observation(39.6f, 1300.0f, false, false, {});
    const auto expected_first = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::seconds>(
            clock->wall_now().time_since_epoch()).count());
    CHECK_EQ(
        learner.learning_for(5, 6, 0.50f, -0.02f).last_updated_unix_seconds,
        expected_first);

    clock->advance(std::chrono::hours(24));
    learner.start_observation(5, 6, 40.0f, 0.50f, -0.02f);
    learner.finish_observation(39.6f, 1310.0f, false, false, {});
    CHECK_EQ(
        learner.learning_for(5, 6, 0.50f, -0.02f).last_updated_unix_seconds,
        expected_first + 24ull * 60ull * 60ull);
}

TEST_CASE(telemetry_channel_freshness_uses_injected_monotonic_clock)
{
    const auto clock = std::make_shared<ManualTimeSource>();
    TelemetryIntegrationFixture fixture({}, {}, clock);
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);

    fixture.emit_required_samples(
        1400.0f, 15.0f, 0.0f, 0.0f, 0.0f, 5, 0.0f);
    CHECK(fixture.host.emit_frame_end());

    clock->advance(std::chrono::milliseconds(2001));
    CHECK(fixture.host.emit_frame_end());
    CHECK(std::any_of(
        fixture.host.log_messages.begin(),
        fixture.host.log_messages.end(),
        [](const std::string& message)
        {
            return message.find(
                "required telemetry is missing or stale") != std::string::npos;
        }));
}


TEST_CASE(shifter_post_neutral_cruise_recovery_clears_when_current_gear_is_already_safe)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    context.forward_ratios.resize(3); // No verified ratios above the current gear.

    constexpr float speed = 6.5f;
    constexpr float cruise_target = 7.0f;
    const float current_rpm = context.calculate_engine_rpm(3, speed);
    const float target_rpm = context.calculate_engine_rpm(3, cruise_target);
    CHECK(current_rpm >= 950.0f);
    CHECK(current_rpm <= 1700.0f);
    CHECK(target_rpm >= 950.0f);
    CHECK(target_rpm <= 1700.0f);

    coasting.set_post_neutral_recovery(true);
    shifter.update_automatic_shifter(
        input, 3, current_rpm, speed, 0.0f, 0.0f, 0.0f,
        true, cruise_target, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    // The controller cannot prove a taller gear, but the verified current
    // ratio is already safe at both current speed and saved cruise speed.
    CHECK(!coasting.is_post_neutral_recovery());
    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(shifter_post_neutral_cruise_recovery_clears_at_effective_top_gear)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    const PowertrainContext context = standard_powertrain();

    coasting.set_post_neutral_recovery(true);
    shifter.update_automatic_shifter(
        input, 6, 1200.0f, 15.0f, 0.0f, 0.0f, 0.0f,
        true, 15.0f, false, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(!coasting.is_post_neutral_recovery());
    CHECK(!shifter.is_shift_in_progress());
}

TEST_CASE(coasting_reset_preserves_cruise_cancellation_observed_during_sailing)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    CHECK(coasting.last_sailing_transition_code() ==
        "sailing.neutral_entry.requested");
    CHECK_EQ(coasting.last_sailing_phase_from(),
        static_cast<int>(SailingPhase::idle));
    CHECK_EQ(coasting.last_sailing_phase_to(),
        static_cast<int>(SailingPhase::neutral_entry_pending));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.last_sailing_transition_code() ==
        "sailing.neutral.confirmed");
    CHECK(coasting.is_automatic_gearbox_handoff());

    // A cruise-active sample proves the game completed cruise disengagement
    // on Neutral entry. A subsequent false sample means the driver cancelled.
    coasting.observe_cruise_state(true);
    coasting.reset(true);

    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 20.0f, 0.0f, 0.0f, false, false, false, context));
}

TEST_CASE(coasting_reset_does_not_invent_cruise_cancellation_before_active_observation)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 12, 22.0f, 1300.0f, 20.0f, config, quiet_log));
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 16, config, quiet_log);
    CHECK(coasting.is_cruise_sailing());

    // If no active cruise sample was ever observed, the game's expected
    // cruise disable on Neutral entry must not be reclassified as cancellation.
    coasting.reset(true);
    CHECK(!coasting.should_restore_from_cruise_sailing(
        0, 20.0f, 0.0f, 0.0f, false, false, false, context));
}


TEST_CASE(automatic_handoff_accepts_verified_takeoff_gear_at_standstill_and_crawl_speed)
{
    Config config;
    config.takeoff_gear = 2;
    const PowertrainContext context = standard_powertrain();

    for (const float speed : {0.0f, 0.25f, 0.50f})
    {
        InputDevice input;
        CoastingController coasting;
        CHECK(coasting.start_cruise_sailing(
            input, 6, 20.0f, 1300.0f, 19.0f, config, quiet_log));

        scs_input_event_t event{};
        // Deliver Neutral, then confirm it to start the Automatic handoff.
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 2u);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.value_bool.value, 0);
        coasting.on_shift_confirmed(
            input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
        CHECK(coasting.is_automatic_gearbox_handoff());

        // Emit the Automatic mode toggle so the following gear readback is
        // evaluated as a game-selected selection, not a pre-existing gear.
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 5u);
        CHECK(event.value_bool.value != 0);
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.value_bool.value, 0);

        // A taller-than-takeoff gear is not a valid launch selection.
        CHECK(!coasting.accept_automatic_gear_selection(
            input, 3, 6, speed, context, config, quiet_log));
        CHECK(coasting.is_automatic_gearbox_handoff());

        // A ratio-verified lower gear is safe and may be accepted even though
        // its calculated engine RPM is below the normal 500 RPM moving floor.
        CHECK(coasting.accept_automatic_gear_selection(
            input, 1, 6, speed, context, config, quiet_log));
        CHECK(coasting.is_automatic_gearbox_handoff());
        CHECK(!input.is_clutch_held());

        // Safe selection queues the return toggle; only the emitted press
        // completes the handoff guard.
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 5u);
        CHECK(event.value_bool.value != 0);
        coasting.update_automatic_gearbox_mode(input, config, quiet_log);
        CHECK(!coasting.is_automatic_gearbox_handoff());
        CHECK_EQ(
            poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
            SCS_RESULT_ok);
        CHECK_EQ(event.input_index, 5u);
        CHECK_EQ(event.value_bool.value, 0);
    }
}

TEST_CASE(automatic_handoff_does_not_apply_crawl_takeoff_rpm_bypass_above_standstill_threshold)
{
    Config config;
    config.takeoff_gear = 2;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();

    CHECK(coasting.start_cruise_sailing(
        input, 6, 20.0f, 1300.0f, 19.0f, config, quiet_log));
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    // At 0.51 m/s the ordinary moving-gear RPM floor is active again.
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 2, 6, 0.51f, context, config, quiet_log));
    CHECK(coasting.is_automatic_gearbox_handoff());
}



TEST_CASE(adaptive_learner_seeds_rate_and_rpm_statistics_from_first_target_gear_frame)
{
    AdaptiveLearner learner;
    learner.start_observation(5, 6, 40.0f, 0.8f, -0.02f);
    learner.mark_shift_acknowledged(1.0f);

    // This first target-gear readback follows the gear change and includes
    // the whole shift interval. Its 1 m/s speed drop is not a post-shift rate.
    learner.on_speed_update(39.0f, 1200.0f, 6, false, {}, 1.0f);
    CHECK(learner.is_observation_pending());

    for (int i = 0; i < 120; ++i)
        learner.on_speed_update(
            39.0f, 1200.0f + static_cast<float>(i),
            6, false, {}, 1.0f);

    CHECK(!learner.is_observation_pending());
    const auto& trained = learner.learning_for(5, 6, 0.8f, -0.02f);
    CHECK_EQ(trained.attempts, 1u);
    CHECK_NEAR(trained.average_post_speed_delta, 0.0f, 0.0001f);
    CHECK_NEAR(trained.minimum_rpm_after, 1200.0f, 0.001f);
    CHECK_NEAR(trained.peak_rpm_after, 1319.0f, 0.001f);
}

TEST_CASE(shifter_grade_detection_disabled_disables_pitch_derived_load_threshold)
{
    const auto load_downshift_requested = [](bool grade_detection_enabled)
    {
        Config config;
        config.adaptive_learning_enabled = false;
        config.grade_detection_enabled = grade_detection_enabled;
        config.load_downshift_rpm = 1100.0f;
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        PowertrainContext context = standard_powertrain();
        context.grade_percent = 1.0f;

        // Accumulate 0.18 m/s of speed loss under cruise torque demand.
        // The mild-grade threshold is 0.25 m/s; the ordinary threshold is
        // 0.15 m/s. Disabling grade detection must select the latter.
        for (int i = 0; i < 12; ++i)
        {
            const float speed = 15.0f - 0.015f * static_cast<float>(i + 1);
            shifter.on_speed_sample(
                speed, -0.015f, 0.80f, 15.0f, 6, 900.0f,
                config, learner, quiet_log, 1.0f,
                context.rpm_limit, context);
        }

        shifter.update_automatic_shifter(
            input, 6, 900.0f, 14.82f, -0.015f, 0.80f, 0.0f,
            true, 15.0f, true, 1, false, 6,
            config, coasting, learner, quiet_log, context);
        return shifter.is_shift_in_progress() &&
               shifter.shift_purpose() == ShiftPurpose::load_downshift;
    };

    CHECK(load_downshift_requested(false));
    CHECK(!load_downshift_requested(true));
}

TEST_CASE(shifter_grade_detection_disabled_does_not_apply_uphill_failure_cooldown)
{
    Config config;
    config.grade_detection_enabled = false;
    config.automatic_shift_cooldown_ms = 0;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    PowertrainContext context = standard_powertrain();
    context.grade_percent = 4.0f;

    simulate_failed_cruise_economy_upshift(
        shifter, input, config, learner, context);
    shifter.update_automatic_shifter(
        input, 5, 1500.0f, 20.0f, 0.0f, 0.50f, 0.0f,
        false, 0.0f, true, 1, false, 6,
        config, coasting, learner, quiet_log, context);

    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.requested_gear(), 6);
}

TEST_CASE(shifter_cruise_upshift_observation_ignores_changed_set_speed)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    AdaptiveLearner learner;
    CoastingController coasting;
    TripTracker tracker;
    PowertrainContext context = standard_powertrain();
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };

    const float source_rpm = context.calculate_engine_rpm(4, 20.0f);
    shifter.update_automatic_shifter(
        input, 4, source_rpm, 20.0f, 0.0f, 0.25f, 0.0f,
        true, 20.0f, true, 1, false, 6,
        config, coasting, learner, logger, context);
    CHECK(shifter.is_shift_in_progress());
    CHECK_EQ(shifter.shift_purpose(), ShiftPurpose::cruise_economy);
    CHECK_EQ(shifter.requested_gear(), 5);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 0u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.value_bool.value, 0);
    shifter.on_gear_update(
        input, 5, 4, 6, config, coasting, learner, tracker, logger);

    // The driver lowered the set speed by 0.50 m/s during the observation,
    // beyond CRUISE_TARGET_SPEED_TOLERANCE. The speed loss is not evidence
    // that the new ratio failed to hold the revised target.
    shifter.on_speed_sample(
        19.80f, -0.20f, 0.25f, 19.50f, 5,
        context.calculate_engine_rpm(5, 19.80f),
        config, learner, logger, 1.0f, context.rpm_limit, context);

    CHECK(std::none_of(
        messages.begin(), messages.end(),
        [](const std::string& message)
        {
            return message.find("cruise economy rejected") != std::string::npos;
        }));
}

TEST_CASE(shifter_cruise_economy_floor_is_bounded_with_learning_enabled_and_disabled)
{
    const auto upshift_requested = [](bool adaptive_learning_enabled,
                                      float configured_floor,
                                      float speed)
    {
        Config config;
        config.adaptive_learning_enabled = adaptive_learning_enabled;
        config.cruise_economy_min_rpm = configured_floor;
        config.multi_upshift_enabled = false;
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        const PowertrainContext context = standard_powertrain();
        const float rpm = context.calculate_engine_rpm(5, speed);

        shifter.update_automatic_shifter(
            input, 5, rpm, speed, 0.0f, 0.20f, 0.0f,
            true, speed, true, 1, false, 6,
            config, coasting, learner, quiet_log, context);
        return shifter.is_shift_in_progress() &&
               shifter.requested_gear() == 6;
    };

    for (const bool adaptive : {false, true})
    {
        // A configured 800 RPM floor is clamped up to 950 RPM; sixth gear
        // lands below that floor at this speed and must not be selected.
        CHECK(!upshift_requested(adaptive, 800.0f, 13.9f));

        // A configured 1,300 RPM floor is clamped down to 1,200 RPM; sixth
        // gear lands above 1,200 but below 1,300 RPM at this speed.
        CHECK(upshift_requested(adaptive, 1300.0f, 18.5f));
    }
}

TEST_CASE(shifter_applies_only_bounded_shift_quality_cruise_floor_guidance)
{
    const auto requests_upshift = [](bool learning_enabled, float quality_nudge, float speed)
    {
        Config config;
        config.adaptive_learning_enabled = learning_enabled;
        config.multi_upshift_enabled = false;
        Shifter shifter;
        InputDevice input;
        CoastingController coasting;
        AdaptiveLearner learner;
        PowertrainContext context = standard_powertrain();
        context.shift_quality_cruise_rpm_nudge = quality_nudge;
        context.shift_quality_cruise_rpm_qualified = true;
        const float rpm = context.calculate_engine_rpm(5, speed);
        shifter.update_automatic_shifter(
            input, 5, rpm, speed, 0.0f, 0.20f, 0.0f,
            true, speed, true, 1, false, 6,
            config, coasting, learner, quiet_log, context);
        return shifter.is_shift_in_progress() && shifter.requested_gear() == 6;
    };

    // At 15.1 m/s, sixth-gear landing RPM is just above the normal 1,000 RPM
    // floor. Poor shift evidence adds 25 RPM and must hold this upshift.
    CHECK(requests_upshift(true, 0.0f, 15.1f));
    CHECK(!requests_upshift(true, 25.0f, 15.1f));

    // At 14.8 m/s, the landing is just below 1,000 RPM. Repeated clean evidence
    // can lower the floor by 15 RPM, but no more than the quality gate allows.
    CHECK(!requests_upshift(true, 0.0f, 14.8f));
    CHECK(requests_upshift(true, -15.0f, 14.8f));

    // Disabling adaptive learning disables learned quality influence too.
    CHECK(requests_upshift(false, 0.0f, 15.1f));
    CHECK(requests_upshift(false, 25.0f, 15.1f));
}

TEST_CASE(shifter_logs_quality_guidance_only_when_qualified_recommendation_changes)
{
    Config config;
    Shifter shifter;
    InputDevice input;
    CoastingController coasting;
    AdaptiveLearner learner;
    PowertrainContext context = standard_powertrain();
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message) messages.emplace_back(message);
    };
    constexpr float speed = 15.1f;
    const float rpm = context.calculate_engine_rpm(5, speed);
    context.shift_quality_cruise_rpm_nudge = 25.0f;
    context.shift_quality_cruise_rpm_qualified = true;

    shifter.update_automatic_shifter(
        input, 5, rpm, speed, 0.0f, 0.20f, 0.0f,
        true, speed, true, 1, false, 6,
        config, coasting, learner, logger, context);
    shifter.update_automatic_shifter(
        input, 5, rpm, speed, 0.0f, 0.20f, 0.0f,
        true, speed, true, 1, false, 6,
        config, coasting, learner, logger, context);

    context.shift_quality_cruise_rpm_nudge = 0.0f;
    shifter.update_automatic_shifter(
        input, 5, rpm, speed, 0.0f, 0.20f, 0.0f,
        true, speed, true, 1, false, 6,
        config, coasting, learner, logger, context);

    const std::vector<std::string> guidance_messages = [&messages]
    {
        std::vector<std::string> filtered;
        for (const auto& message : messages)
            if (message.find("shift-quality cruise guidance changed") != std::string::npos)
                filtered.push_back(message);
        return filtered;
    }();
    CHECK_EQ(guidance_messages.size(), 2u);
    CHECK(guidance_messages[0].find("RPM-floor adjustment +25 RPM") != std::string::npos);
    CHECK(guidance_messages[1].find("RPM-floor adjustment +0 RPM") != std::string::npos);
}

TEST_CASE(coasting_cruise_resume_wait_message_is_logged_only_once_after_input_shutdown)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext context = standard_powertrain();
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);

    // Emit Automatic mode, then accept the safe gear and emit the return key.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK(coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, context, config, logger));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    // An inactive/shut-down SCS device cannot accept the cruise-resume
    // request. Repeated controller updates must not flood the shift log.
    input.shutdown();
    for (int i = 0; i < 300; ++i)
        coasting.update_automatic_gearbox_mode(input, config, logger);

    CHECK_EQ(coasting.sailing_phase(), SailingPhase::cruise_resume_pending);
    CHECK(coasting.is_cruise_resume_pending());
    coasting.reset(false);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::idle);

    CHECK_EQ(
        std::count_if(
            messages.begin(), messages.end(),
            [](const std::string& message)
            {
                return message.find("cruise resume waits for the semantic input device") != std::string::npos;
            }),
        1);
}


TEST_CASE(automatic_handoff_uses_neutral_entry_ratio_snapshot_when_live_ratios_disappear)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext entry_context = standard_powertrain();
    std::vector<std::string> messages;
    const auto logger = [&messages](const char* message)
    {
        if (message)
            messages.emplace_back(message);
    };
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, logger,
        entry_context, 6));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, logger);
    CHECK(coasting.is_automatic_gearbox_handoff());

    // Automatic was emitted, but a truck-configuration refresh clears the
    // live ratio metadata before the game reports its selected forward gear.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    CHECK(coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, PowertrainContext{}, config, logger));
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(std::any_of(
        messages.begin(), messages.end(),
        [](const std::string& message)
        {
            return message.find("validating the selected gear against the complete ratio snapshot") !=
                   std::string::npos;
        }));

    // A validated gear still waits for the return-to-Sequential keypress to
    // be emitted; the snapshot is no longer needed after this point.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    coasting.update_automatic_gearbox_mode(input, config, logger);
    CHECK(!coasting.is_automatic_gearbox_handoff());
}

TEST_CASE(automatic_handoff_ratio_snapshot_survives_preserving_telemetry_reset)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext entry_context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log,
        entry_context, 6));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);
    coasting.reset(true);
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, PowertrainContext{}, config, quiet_log));
}

TEST_CASE(automatic_handoff_ratio_snapshot_rejects_gears_above_entry_maximum)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext entry_context = standard_powertrain();
    entry_context.forward_ratios.push_back(0.80f);
    const PowertrainContext live_context = entry_context;
    scs_input_event_t event{};

    // The full ratio table contains seven gears, but the effective maximum at
    // Neutral entry was six. A later larger live limit must not extend it.
    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log,
        entry_context, 6));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    CHECK(!coasting.accept_automatic_gear_selection(
        input, 7, 7, 18.14f, live_context, config, quiet_log));
    CHECK(coasting.is_automatic_gearbox_handoff());
}

TEST_CASE(automatic_handoff_fails_closed_after_snapshot_invalidation)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    const PowertrainContext entry_context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log,
        entry_context, 6));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    coasting.on_shift_confirmed(
        input, ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);

    // A known truck identity change invalidates the old ratio table. With no
    // fresh ratio metadata for the replacement truck, the handoff must wait.
    coasting.invalidate_cruise_sailing_ratio_snapshot();
    CHECK_EQ(coasting.sailing_phase(), SailingPhase::neutral_sailing);
    CHECK(!coasting.accept_automatic_gear_selection(
        input, 6, 6, 18.14f, PowertrainContext{}, config, quiet_log));
    CHECK(coasting.is_automatic_gearbox_handoff());
}

TEST_CASE(automatic_handoff_ratio_aware_entry_refuses_incomplete_snapshot)
{
    Config config;
    InputDevice input;
    CoastingController coasting;
    PowertrainContext incomplete = standard_powertrain();
    incomplete.forward_ratios[2] = 0.0f;

    CHECK(!coasting.start_cruise_sailing(
        input, 6, 24.0f, 1300.0f, 22.0f, config, quiet_log,
        incomplete, 6));
    CHECK(!coasting.is_cruise_sailing_pending());
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}


TEST_CASE(cruise_sailing_phase_machine_has_one_authoritative_restore_path)
{
    ecodrive::Config config;
    ecodrive::InputDevice input;
    ecodrive::CoastingController coasting;
    const ecodrive::PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK_EQ(coasting.sailing_phase(), ecodrive::SailingPhase::idle);

    CHECK(coasting.start_cruise_sailing(
        input, 6, 23.5f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_entry_pending);
    CHECK(coasting.is_cruise_sailing_pending());
    CHECK(!coasting.is_cruise_sailing());
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK(!coasting.is_post_neutral_recovery());

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK(event.value_bool.value != 0);

    coasting.on_shift_confirmed(
        input, ecodrive::ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_sailing);
    CHECK(coasting.is_cruise_sailing());
    CHECK(!coasting.is_cruise_sailing_pending());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_post_neutral_recovery());

    // A pedal request enters Automatic-owned selection. The existing helper
    // drives every emitted mode/Drive event and verifies the safe gear before
    // allowing the return key and cruise-resume request.
    coasting.start_restore_if_needed(
        input, 0, 23.5f, 0.20f, false, true, false,
        1, 6, config, quiet_log, context, true, true,
        "phase-machine regression test");
    CHECK(coasting.is_cruise_sailing_recovery());
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::automatic_selection_pending);
    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.is_restore_in_progress());
    CHECK(coasting.is_automatic_gearbox_handoff());
    CHECK(!coasting.is_post_neutral_recovery());
    CHECK(!input.is_clutch_held());

    const int safe_gear = coasting.restore_target_gear();
    CHECK(safe_gear >= 1);
    CHECK(coasting.accept_automatic_gear_selection(
        input, safe_gear, 6, 23.5f, context, config, quiet_log) == false);
    // A protected restore requires the game's separate Drive press before a
    // selected Automatic gear can be accepted.
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::automatic_selection_pending);

    complete_restore_with_fresh_clutch_readback(
        coasting, input, safe_gear, 6, 23.5f, config, quiet_log);

    CHECK(input.cruise_resume_pending());
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::post_neutral_recovery);
    CHECK(!coasting.is_cruise_sailing_pending());
    CHECK(!coasting.is_cruise_sailing());
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK(coasting.is_post_neutral_recovery());
    CHECK(coasting.is_cruise_sailing_recovery());
    CHECK(!input.is_clutch_held());
}


TEST_CASE(cruise_sailing_resume_after_driver_demand_is_configurable)
{
    ecodrive::Config config;
    CHECK(config.cruise_sailing_resume_cruise_after_demand);

    std::istringstream config_input(
        "cruise_sailing_resume_cruise_after_demand=false\n");
    CHECK(config.load_from_stream(config_input));
    CHECK(!config.cruise_sailing_resume_cruise_after_demand);

    ecodrive::InputDevice input;
    ecodrive::CoastingController coasting;
    const ecodrive::PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 23.5f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    coasting.on_shift_confirmed(
        input, ecodrive::ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_sailing);

    // A driver-demand restore still selects a safe gear, but the opt-out
    // prevents the saved cruise speed from being queued after recovery.
    coasting.start_restore_if_needed(
        input, 0, 23.5f, 0.20f, false, true, false,
        1, 6, config, quiet_log, context, true, true,
        "configurable-resume regression test");
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::automatic_selection_pending);
    const int safe_gear = coasting.restore_target_gear();
    CHECK(safe_gear >= 1);

    complete_restore_with_fresh_clutch_readback(
        coasting, input, safe_gear, 6, 23.5f, config, quiet_log);

    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::post_neutral_recovery);
    CHECK(!coasting.is_cruise_resume_pending());
    CHECK(!input.cruise_resume_pending());
}


TEST_CASE(cruise_sailing_phase_machine_distinguishes_abort_from_preserved_handoff)
{
    ecodrive::Config config;
    ecodrive::InputDevice input;
    ecodrive::CoastingController coasting;
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 23.5f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_entry_pending);
    coasting.on_neutralize_failed(input);
    CHECK_EQ(coasting.sailing_phase(), ecodrive::SailingPhase::aborted);
    CHECK(!coasting.is_cruise_sailing_pending());
    CHECK(!coasting.is_cruise_sailing());
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_automatic_gearbox_handoff());

    // An aborted transaction can be followed by a fresh entry.
    CHECK(coasting.start_cruise_sailing(
        input, 6, 23.5f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_entry_pending);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK(event.value_bool.value != 0);

    coasting.on_shift_confirmed(
        input, ecodrive::ShiftPurpose::neutralize, 0, 6, config, quiet_log);
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_sailing);

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK(event.value_bool.value != 0);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);

    // A telemetry-only reset preserves the real Automatic handoff contract.
    coasting.reset();
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_sailing);
    CHECK(coasting.is_cruise_sailing());
    CHECK(coasting.is_automatic_gearbox_handoff());

    // Input-device inactivity is an explicit lifecycle boundary: abandon the
    // handoff, rather than pretending the mode key was reversed or confirmed.
    coasting.reset(false);
    CHECK_EQ(coasting.sailing_phase(), ecodrive::SailingPhase::idle);
    CHECK(!coasting.is_cruise_sailing_pending());
    CHECK(!coasting.is_cruise_sailing());
    CHECK(!coasting.is_restore_in_progress());
    CHECK(!coasting.is_automatic_gearbox_handoff());
    CHECK(!coasting.is_post_neutral_recovery());
}


TEST_CASE(cruise_sailing_phase_machine_preserves_explicit_cruise_cancellation)
{
    ecodrive::Config config;
    ecodrive::InputDevice input;
    ecodrive::CoastingController coasting;
    const ecodrive::PowertrainContext context = standard_powertrain();
    scs_input_event_t event{};

    CHECK(coasting.start_cruise_sailing(
        input, 6, 23.5f, 1300.0f, 22.0f, config, quiet_log));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 2u);
    coasting.on_shift_confirmed(
        input, ecodrive::ShiftPurpose::neutralize, 0, 6, config, quiet_log);

    // The game can re-enable cruise after Neutral has settled. A later
    // disable is then an observed driver cancellation, unlike the expected
    // disable that can accompany the Neutral entry itself.
    coasting.observe_cruise_state(true);
    coasting.observe_cruise_state(false);
    CHECK(coasting.cruise_was_active_during_sailing());
    CHECK(coasting.should_restore_from_cruise_sailing(
        0, 23.5f, 0.0f, 0.0f, false, false, false, context));
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::neutral_sailing);

    coasting.start_restore_if_needed(
        input, 0, 23.5f, 0.20f, false, true, false,
        1, 6, config, quiet_log, context);
    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::automatic_selection_pending);
    CHECK(coasting.is_restore_in_progress());

    const int safe_gear = coasting.restore_target_gear();
    CHECK(safe_gear >= 1);
    complete_restore_with_fresh_clutch_readback(
        coasting, input, safe_gear, 6, 23.5f, config, quiet_log);

    CHECK_EQ(
        coasting.sailing_phase(),
        ecodrive::SailingPhase::post_neutral_recovery);
    CHECK(!coasting.is_cruise_resume_pending());
    CHECK(!input.cruise_resume_pending());
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
}


TEST_CASE(telemetry_gearbox_mode_resync_cancels_pending_neutral_handoff_without_gear_or_toggle_input)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);
    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);

    CHECK(TelemetryTestAccess::start_automatic_handoff(telemetry));
    CHECK(TelemetryTestAccess::automatic_handoff_active(telemetry));
    CHECK(TelemetryTestAccess::gearbox_mode_toggle_pending(telemetry));
    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK(input.request_command(InputDevice::Command::gear_drive));

    TelemetryTestAccess::set_resync_request(telemetry, 1);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));

    CHECK(!TelemetryTestAccess::resync_required(telemetry));
    CHECK(!TelemetryTestAccess::automatic_handoff_active(telemetry));
    CHECK(!TelemetryTestAccess::gearbox_mode_toggle_pending(telemetry));
    CHECK(!input.is_gear_drive_pending());
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 0u);
    CHECK(!TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(telemetry_gearbox_mode_resync_never_retries_an_already_emitted_toggle_press)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);
    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);

    CHECK(input.request_command(InputDevice::Command::gearbox_mode_toggle));
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 1);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 1u);

    CHECK(input.request_command(InputDevice::Command::gear_up));
    CHECK(input.request_command(InputDevice::Command::gear_drive));
    TelemetryTestAccess::set_resync_request(telemetry, 1);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));

    // The already-delivered keypress is paired with its one release. Resync
    // must not issue a second transemi press or any gear-selection command.
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_ok);
    CHECK_EQ(event.input_index, 5u);
    CHECK_EQ(event.value_bool.value, 0);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 1u);
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(telemetry_gearbox_mode_resync_consumes_rejected_tokens_and_requires_a_newer_safe_request)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);
    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);

    CHECK(TelemetryTestAccess::start_automatic_handoff(telemetry));
    CHECK(TelemetryTestAccess::gearbox_mode_toggle_pending(telemetry));
    CHECK(input.request_command(InputDevice::Command::gear_up));

    TelemetryTestAccess::set_resync_request(telemetry, 1);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.11f));
    CHECK(TelemetryTestAccess::resync_required(telemetry));
    CHECK(!TelemetryTestAccess::gearbox_mode_toggle_pending(telemetry));
    CHECK_EQ(input.pending_command(), InputDevice::Command::none);

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    // Retrying the same token after stopping is deliberately a no-op.
    CHECK(!TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    CHECK(TelemetryTestAccess::resync_required(telemetry));

    // A newer token is also rejected while the game reports Neutral.
    TelemetryTestAccess::set_resync_request(telemetry, 2);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 0, 0.0f));
    CHECK(TelemetryTestAccess::resync_required(telemetry));

    // Only a third, new token with a valid forward gear at standstill clears
    // the lockout.
    TelemetryTestAccess::set_resync_request(telemetry, 3);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    CHECK(!TelemetryTestAccess::resync_required(telemetry));

    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 0u);
    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(telemetry_gearbox_mode_resync_supports_manual_mode_correction_without_an_active_handoff)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);
    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);
    CHECK(!TelemetryTestAccess::automatic_handoff_active(telemetry));

    // The SDK cannot report an unrelated manual mode change. The driver's
    // explicit acknowledgement resets assumptions without synthesizing input.
    // The value persisted at plugin startup is a baseline, not a replay.
    TelemetryTestAccess::set_resync_counter_baseline(telemetry, 3);
    TelemetryTestAccess::set_resync_request(telemetry, 3);
    CHECK(!TelemetryTestAccess::process_resync_request(telemetry, 2, 0.0f));
    TelemetryTestAccess::set_resync_request(telemetry, 4);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 2, 0.0f));
    CHECK(!TelemetryTestAccess::resync_required(telemetry));
    CHECK(!TelemetryTestAccess::automatic_handoff_active(telemetry));
    CHECK(!TelemetryTestAccess::process_resync_request(telemetry, 2, 0.0f));

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 0u);
    input.shutdown();
    g_fake_scs_input_host = nullptr;
}

TEST_CASE(telemetry_input_deactivation_during_automatic_handoff_locks_out_control_until_resync)
{
    TelemetryIntegrationFixture fixture;
    CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
    CHECK(TelemetryTestAccess::start_automatic_handoff(fixture.telemetry));
    CHECK(TelemetryTestAccess::gearbox_mode_toggle_pending(fixture.telemetry));

    // The SCS device drops while the game-side mode is uncertain. A
    // counter edited while inactive is consumed as a rejected request.
    fixture.input_host.set_active(false);
    TelemetryTestAccess::set_resync_request(fixture.telemetry, 1);
    CHECK(fixture.host.emit_frame_end());
    CHECK(TelemetryTestAccess::resync_required(fixture.telemetry));
    CHECK(!TelemetryTestAccess::process_resync_request(
        fixture.telemetry, 1, 0.0f));

    fixture.input_host.set_active(true);
    fixture.emit_required_samples(
        1800.0f, 15.0f, 0.65f, 0.65f, 0.0f, 3, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());

    // Even after the input device returns, the lockout blocks the high-RPM
    // upshift that would otherwise be eligible.
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK(TelemetryTestAccess::resync_required(fixture.telemetry));

    // The driver confirms Sequential and a forward gear while stopped, then
    // advances the counter. This frame clears the lockout without input.
    TelemetryTestAccess::set_resync_request(fixture.telemetry, 2);
    fixture.emit_required_samples(
        900.0f, 0.0f, 0.0f, 0.0f, 0.5f, 1, 0.0f);
    CHECK(fixture.host.emit_float("truck.cruise_control", 0.0f));
    CHECK(fixture.host.emit_frame_end());
    CHECK(!TelemetryTestAccess::resync_required(fixture.telemetry));
    CHECK_EQ(
        poll_input(fixture.input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(fixture.input.gearbox_mode_toggle_press_count(), 0u);
}

TEST_CASE(telemetry_input_shutdown_during_automatic_handoff_requires_new_resync_after_reactivation)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);
    CHECK(TelemetryTestAccess::start_automatic_handoff(telemetry));
    CHECK(TelemetryTestAccess::gearbox_mode_toggle_pending(telemetry));

    telemetry.on_input_device_shutdown();
    CHECK(TelemetryTestAccess::resync_required(telemetry));
    CHECK(!TelemetryTestAccess::automatic_handoff_active(telemetry));
    input.shutdown();

    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    // Re-registration alone and an unchanged counter cannot clear the lockout.
    CHECK(!TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    CHECK(TelemetryTestAccess::resync_required(telemetry));
    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);

    TelemetryTestAccess::set_resync_request(telemetry, 1);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    CHECK(!TelemetryTestAccess::resync_required(telemetry));
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 0u);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}


TEST_CASE(telemetry_gearbox_mode_resync_requires_an_explicit_scs_active_callback)
{
    InputDevice input;
    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);
    TelemetryTestAccess::set_resync_request(telemetry, 1);

    // Unknown is not treated as active. The token is consumed and the lockout
    // remains until the SCS device has explicitly reported active.
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    CHECK(TelemetryTestAccess::resync_required(telemetry));

    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    TelemetryTestAccess::set_resync_request(telemetry, 2);
    CHECK(TelemetryTestAccess::process_resync_request(telemetry, 1, 0.0f));
    CHECK(!TelemetryTestAccess::resync_required(telemetry));

    scs_input_event_t event{};
    CHECK_EQ(
        poll_input(input, event, SCS_INPUT_EVENT_CALLBACK_FLAG_first_in_frame),
        SCS_RESULT_not_found);
    CHECK_EQ(input.gearbox_mode_toggle_press_count(), 0u);

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}


TEST_CASE(telemetry_input_shutdown_during_post_neutral_recovery_still_requires_mode_resynchronization)
{
    FakeSCSInputHost host;
    g_fake_scs_input_host = &host;
    InputDevice input;
    CHECK_EQ(input.register_device(fake_input_register_device), SCS_RESULT_ok);
    host.set_active(true);

    Telemetry telemetry(input);
    TelemetryTestAccess::set_forward_gear_count(telemetry, 6);
    TelemetryTestAccess::enter_post_neutral_recovery(telemetry);
    CHECK(!TelemetryTestAccess::automatic_handoff_active(telemetry));

    // The post-neutral phase remains part of the unfinished recovery
    // window even though the primary Automatic handoff predicate is false.
    telemetry.on_input_device_shutdown();
    CHECK(TelemetryTestAccess::resync_required(telemetry));
    CHECK(!TelemetryTestAccess::automatic_handoff_active(telemetry));

    input.shutdown();
    g_fake_scs_input_host = nullptr;
}


TEST_CASE(telemetry_active_profile_admin_counters_use_startup_baseline_and_monotonic_tokens)
{
    const auto config_path =
        std::filesystem::temp_directory_path() /
        ("ecodrive_profile_admin_counters_" +
         std::to_string(GetCurrentProcessId()) + ".cfg");
    {
        std::ofstream config_file(config_path);
        config_file
            << "truck_knowledge_report_request=13\n"
            << "truck_knowledge_export_request=17\n"
            << "truck_knowledge_reset_request=29\n";
        CHECK(config_file.good());
    }

    {
        TelemetryIntegrationFixture fixture({}, config_path.string());
        CHECK_EQ(fixture.initialization_result, SCS_RESULT_ok);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            17u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            29u);

        // Startup values are baselines, not delayed commands. Incomplete truck
        // metadata ensures later increments are consumed without side effects.
        TelemetryTestAccess::set_truck_configuration_incomplete(
            fixture.telemetry, true);
        TelemetryTestAccess::set_profile_admin_requests(
            fixture.telemetry, 17u, 29u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            17u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            29u);

        // Each increase is consumed once; repeating the same token is inert.
        TelemetryTestAccess::set_profile_admin_requests(
            fixture.telemetry, 18u, 30u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            18u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            30u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            18u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            30u);

        // A decrease establishes a new baseline but is not itself a command.
        TelemetryTestAccess::set_profile_admin_requests(
            fixture.telemetry, 17u, 29u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            17u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            29u);

        TelemetryTestAccess::set_profile_admin_requests(
            fixture.telemetry, 18u, 30u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            18u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            30u);

        // Unsigned counter rollover is treated as a baseline decrease. The
        // following increment is then a fresh, valid one-shot request.
        const unsigned maximum = std::numeric_limits<unsigned>::max();
        TelemetryTestAccess::set_profile_admin_baselines(
            fixture.telemetry, maximum, maximum);
        TelemetryTestAccess::set_profile_admin_requests(
            fixture.telemetry, 0u, 0u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            0u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            0u);

        TelemetryTestAccess::set_profile_admin_requests(
            fixture.telemetry, 1u, 1u);
        TelemetryTestAccess::process_profile_export(fixture.telemetry);
        TelemetryTestAccess::process_profile_reset(fixture.telemetry);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_export_baseline(fixture.telemetry),
            1u);
        CHECK_EQ(
            TelemetryTestAccess::profile_admin_reset_baseline(fixture.telemetry),
            1u);
    }

    std::filesystem::remove(config_path);
}


TEST_CASE(telemetry_active_truck_profile_export_then_reset_is_scoped_and_persisted)
{
    InputDevice input;
    Telemetry telemetry(input);

    TruckKnowledgeDescriptor active;
    active.identity = "admin-actions-active-" + std::to_string(GetCurrentProcessId());
    active.brand = "Test";
    active.name = "Active Test Truck";
    active.forward_gears = 8;
    active.differential_ratio = 3.20f;
    active.rpm_limit = 2300.0f;
    active.forward_ratios = {4.0f, 3.0f, 2.4f, 1.9f, 1.55f, 1.25f, 1.0f, 0.82f};
    TruckKnowledgeDescriptor other = active;
    other.identity += "-other";
    other.name = "Other Test Truck";

    TelemetryTestAccess::prepare_active_profile(telemetry, active, other);
    std::cerr << "[PROFILE ADMIN] seeded active and unrelated truck cards\n";
    const std::string catalogue_path =
        TelemetryTestAccess::truck_knowledge_path(telemetry);
    const std::string adaptive_path =
        TelemetryTestAccess::learning_file_path(telemetry);
    const std::string journal_path =
        TelemetryTestAccess::pending_journal_path(telemetry);
    const std::string export_root =
        TelemetryTestAccess::export_directory_path(telemetry);
    CHECK(!catalogue_path.empty());
    CHECK(!adaptive_path.empty());
    CHECK(!journal_path.empty());
    CHECK(!export_root.empty());
    if (catalogue_path.empty() || adaptive_path.empty() ||
        journal_path.empty() || export_root.empty())
        return;

    struct Backup
    {
        std::string path;
        bool existed = false;
        std::string contents;

        explicit Backup(std::string value) : path(std::move(value))
        {
            if (path.empty())
                return;
            std::ifstream input(path, std::ios::in | std::ios::binary);
            if (input.is_open())
            {
                existed = true;
                contents.assign(
                    std::istreambuf_iterator<char>(input),
                    std::istreambuf_iterator<char>());
            }
        }

        void restore() const
        {
            if (path.empty())
                return;
            if (existed)
            {
                std::ofstream output(
                    path, std::ios::out | std::ios::trunc | std::ios::binary);
                output.write(
                    contents.data(),
                    static_cast<std::streamsize>(contents.size()));
            }
            else
            {
                std::error_code error;
                std::filesystem::remove(
                    native_path_from_utf8(path), error);
            }
        }
    };

    const std::string profile_key = learning_profile_key(
        active.identity, active.forward_gears,
        active.differential_ratio, active.forward_ratios);
    const std::vector<std::string> legacy_paths =
        legacy_learning_paths_from_module_paths(
            profile_key,
            TelemetryTestAccess::persistence_module_path(telemetry),
            TelemetryTestAccess::persistence_executable_path(telemetry));
    const std::string legacy_path =
        legacy_paths.empty() ? std::string{} : legacy_paths.front();

    Backup catalogue_backup(catalogue_path);
    Backup adaptive_backup(adaptive_path);
    Backup journal_backup(journal_path);
    Backup legacy_backup(legacy_path);

    const unsigned request =
        3000000000u + static_cast<unsigned>(GetCurrentProcessId());
    const unsigned collision_request = request + 1u;
    const unsigned successful_request = request + 2u;
    TelemetryTestAccess::set_profile_admin_baselines(telemetry, 0u, 0u);
    TelemetryTestAccess::save_learning_for_current_truck(telemetry);
    TelemetryTestAccess::save_catalogue(telemetry);

    const std::string expected_adaptive_snapshot =
        TelemetryTestAccess::adaptive_profile_snapshot(telemetry);
    CHECK(!expected_adaptive_snapshot.empty());

    const std::string legacy_sentinel = "legacy-profile-must-remain-untouched";
    if (!legacy_path.empty())
    {
        std::ofstream legacy(
            native_path_from_utf8(legacy_path),
            std::ios::out | std::ios::trunc | std::ios::binary);
        legacy << legacy_sentinel;
        CHECK(legacy.good());
    }

    const std::string adaptive_filename =
        native_path_from_utf8(adaptive_path).filename().u8string();
    const auto export_directory_for = [&](unsigned counter)
    {
        const std::string folder =
            "request-" + std::to_string(counter) + "-" +
            adaptive_filename.substr(0, adaptive_filename.size() - 4u);
        return export_root + folder + "\\";
    };
    const std::string incomplete_directory =
        export_directory_for(request);
    const std::string collision_directory =
        export_directory_for(collision_request);
    const std::string export_directory =
        export_directory_for(successful_request);
    const std::string exported_adaptive = export_directory + adaptive_filename;
    const std::string exported_card =
        export_directory + "ecodrive-truck-card.dat";
    const std::string exported_manifest =
        export_directory + "README.txt";

    // A counter change while truck metadata is incomplete is consumed but must
    // not create an archive or clear the active card. The next valid request
    // must use a higher counter value.
    TelemetryTestAccess::set_profile_admin_requests(
        telemetry, request, request);
    TelemetryTestAccess::set_truck_configuration_incomplete(telemetry, true);
    TelemetryTestAccess::process_profile_export(telemetry);
    TelemetryTestAccess::process_profile_reset(telemetry);
    CHECK(!std::filesystem::exists(
        native_path_from_utf8(incomplete_directory)));
    CHECK_EQ(
        TelemetryTestAccess::active_truck_card(telemetry).valid_driving_seconds,
        300u);
    CHECK_EQ(
        TelemetryTestAccess::active_truck_card(telemetry).wheel_radius_samples,
        20u);

    // Pre-create the next request folder. Export must refuse to overwrite any
    // existing archive, including its manifest and any operator-supplied file.
    TelemetryTestAccess::set_truck_configuration_incomplete(telemetry, false);
    std::error_code directory_error;
    (void)std::filesystem::create_directories(
        native_path_from_utf8(collision_directory), directory_error);
    CHECK(!directory_error);
    CHECK(std::filesystem::is_directory(
        native_path_from_utf8(collision_directory)));
    const std::string sentinel = "existing-export-must-remain-byte-identical";
    const std::string sentinel_path = collision_directory + "README.txt";
    {
        std::ofstream sentinel_file(
            native_path_from_utf8(sentinel_path),
            std::ios::out | std::ios::binary | std::ios::trunc);
        sentinel_file << sentinel;
        CHECK(sentinel_file.good());
    }
    TelemetryTestAccess::set_profile_admin_requests(
        telemetry, collision_request, request);
    TelemetryTestAccess::process_profile_export(telemetry);
    CHECK_EQ(
        TelemetryTestAccess::read_persistence_file(telemetry, sentinel_path),
        sentinel);
    CHECK(!std::filesystem::exists(
        native_path_from_utf8(collision_directory + adaptive_filename)));
    CHECK(!std::filesystem::exists(
        native_path_from_utf8(collision_directory + "ecodrive-truck-card.dat")));

    // A subsequent, fresh counter creates a separate complete archive.
    TelemetryTestAccess::set_profile_admin_requests(
        telemetry, successful_request, request);
    TelemetryTestAccess::process_profile_export(telemetry);
    std::cerr << "[PROFILE ADMIN] export handler returned\n";

    const std::string adaptive_export_contents =
        TelemetryTestAccess::read_persistence_file(
            telemetry, exported_adaptive);
    const std::string card_export_contents =
        TelemetryTestAccess::read_persistence_file(
            telemetry, exported_card);
    const std::string manifest_contents =
        TelemetryTestAccess::read_persistence_file(
            telemetry, exported_manifest);
    CHECK(adaptive_export_contents.find("ECODRIVE_LEARNING 3") == 0);
    CHECK_EQ(adaptive_export_contents, expected_adaptive_snapshot);
    CHECK(card_export_contents.find("ECODRIVE_TRUCK_KNOWLEDGE 5") == 0);
    CHECK(manifest_contents.find(
        "not a replacement for the live multi-truck") != std::string::npos);

    // The exported adaptive learner must be independently loadable and retain
    // actual learned data, not merely have a plausible schema header.
    AdaptiveLearner exported_learner;
    std::istringstream exported_learner_input(adaptive_export_contents);
    CHECK(exported_learner.load_from_stream(exported_learner_input));
    CHECK(exported_learner.has_data());

    TruckKnowledgeCatalog exported_catalogue;
    std::istringstream exported_card_input(card_export_contents);
    const bool exported_card_loaded =
        exported_catalogue.load_from_stream(exported_card_input);
    CHECK(exported_card_loaded);
    if (exported_card_loaded && exported_catalogue.cards().size() == 1u)
    {
        CHECK_EQ(exported_catalogue.cards()[0].descriptor.identity, active.identity);
        CHECK_EQ(exported_catalogue.cards()[0].wheel_radius_samples, 20u);
    }
    else
    {
        CHECK_EQ(exported_catalogue.cards().size(), 1u);
    }
    std::cerr << "[PROFILE ADMIN] export files reloaded successfully\n";

    // Even when a path contains parent-directory components, the export
    // accepts only the canonical learning filename and a hexadecimal profile
    // hash. A malformed leaf must not create an archive directory.
    const unsigned invalid_hash_request = successful_request + 1u;
    const std::string invalid_hash_filename =
        "ecodrive-learning-0123456789abcdeg.dat";
    const std::string invalid_hash_directory =
        export_root + "request-" + std::to_string(invalid_hash_request) + "-" +
        invalid_hash_filename.substr(0, invalid_hash_filename.size() - 4u) + "\\";
    TelemetryTestAccess::set_learning_file_path(
        telemetry, export_root + "..\\" + invalid_hash_filename);
    TelemetryTestAccess::set_profile_admin_requests(
        telemetry, invalid_hash_request, request);
    TelemetryTestAccess::process_profile_export(telemetry);
    CHECK(!std::filesystem::exists(
        native_path_from_utf8(invalid_hash_directory)));

    const unsigned invalid_suffix_request = successful_request + 2u;
    const std::string invalid_suffix_filename =
        "ecodrive-learning-0123456789abcdef.tmp";
    const std::string invalid_suffix_directory =
        export_root + "request-" + std::to_string(invalid_suffix_request) + "-" +
        invalid_suffix_filename.substr(0, invalid_suffix_filename.size() - 4u) + "\\";
    TelemetryTestAccess::set_learning_file_path(
        telemetry, export_root + "nested\\" + invalid_suffix_filename);
    TelemetryTestAccess::set_profile_admin_requests(
        telemetry, invalid_suffix_request, request);
    TelemetryTestAccess::process_profile_export(telemetry);
    CHECK(!std::filesystem::exists(
        native_path_from_utf8(invalid_suffix_directory)));

    // Restore the canonical path before testing reset and restart persistence.
    TelemetryTestAccess::set_learning_file_path(telemetry, adaptive_path);

    // Reset remains independently protected by the same complete-metadata
    // requirement. The incomplete request above was consumed without mutation;
    // a later increment performs the reset after the archive is safely written.
    TelemetryTestAccess::set_profile_admin_requests(
        telemetry, successful_request, successful_request);
    TelemetryTestAccess::process_profile_reset(telemetry);
    std::cerr << "[PROFILE ADMIN] reset handler returned\n";
    CHECK_EQ(TelemetryTestAccess::active_card_index(telemetry), 0u);
    const TruckKnowledgeCard reset_card =
        TelemetryTestAccess::active_truck_card(telemetry);
    CHECK_EQ(reset_card.descriptor.identity, active.identity);
    CHECK_EQ(TruckKnowledgeCatalog::descriptor_fingerprint(reset_card.descriptor),
        TruckKnowledgeCatalog::descriptor_fingerprint(active));
    CHECK_EQ(reset_card.valid_driving_seconds, 0u);
    CHECK_EQ(reset_card.wheel_radius_samples, 0u);
    CHECK(reset_card.shift_quality.empty());
    CHECK(reset_card.borrowed_source_identity.empty());
    CHECK_EQ(TelemetryTestAccess::local_shift_observations(telemetry), 0u);
    CHECK(!TelemetryTestAccess::local_recommendations_enabled(telemetry));

    const PowertrainContext context = TelemetryTestAccess::context(telemetry);
    CHECK(!context.wheel_radius_calibrated);
    CHECK_NEAR(context.wheel_radius, 0.51f, 0.0001f);
    CHECK_NEAR(context.learned_upshift_rpm_bias, 0.0f, 0.0001f);
    CHECK_NEAR(context.borrowed_cruise_rpm_floor_nudge, 0.0f, 0.0001f);

    const std::string saved_catalogue =
        TelemetryTestAccess::read_persistence_file(
            telemetry, catalogue_path);
    TruckKnowledgeCatalog reloaded_catalogue;
    std::istringstream reloaded_catalogue_input(saved_catalogue);
    CHECK(reloaded_catalogue.load_from_stream(reloaded_catalogue_input));
    CHECK_EQ(reloaded_catalogue.cards().size(), 2u);
    CHECK_EQ(reloaded_catalogue.cards()[0].descriptor.identity, active.identity);
    CHECK_EQ(reloaded_catalogue.cards()[0].valid_driving_seconds, 0u);
    CHECK_EQ(reloaded_catalogue.cards()[1].descriptor.identity, other.identity);
    CHECK_EQ(reloaded_catalogue.cards()[1].valid_driving_seconds, 120u);
    CHECK_EQ(reloaded_catalogue.total_gear_observations(1), 1u);

    const std::string saved_adaptive =
        TelemetryTestAccess::read_persistence_file(
            telemetry, adaptive_path);
    AdaptiveLearner reloaded_adaptive;
    std::istringstream reloaded_adaptive_input(saved_adaptive);
    CHECK(reloaded_adaptive.load_from_stream(reloaded_adaptive_input));
    CHECK(!reloaded_adaptive.has_data());

    // Reconstruct telemetry from scratch and load the reset snapshots through
    // the production persistence loaders, not just standalone parsers.
    InputDevice restarted_input;
    Telemetry restarted_telemetry(restarted_input);
    TelemetryTestAccess::load_learning_for_truck(
        restarted_telemetry, profile_key);
    CHECK(!TelemetryTestAccess::adaptive_profile_has_data(restarted_telemetry));
    CHECK_EQ(
        TelemetryTestAccess::adaptive_profile_snapshot(restarted_telemetry),
        saved_adaptive);

    TelemetryTestAccess::load_truck_knowledge_catalog(restarted_telemetry);
    const auto& restarted_cards =
        TelemetryTestAccess::truck_knowledge_catalog(restarted_telemetry).cards();
    CHECK_EQ(restarted_cards.size(), 2u);
    if (restarted_cards.size() == 2u)
    {
        CHECK_EQ(restarted_cards[0].descriptor.identity, active.identity);
        CHECK_EQ(restarted_cards[0].valid_driving_seconds, 0u);
        CHECK_EQ(restarted_cards[0].wheel_radius_samples, 0u);
        CHECK(restarted_cards[0].shift_quality.empty());
        CHECK_EQ(restarted_cards[1].descriptor.identity, other.identity);
        CHECK_EQ(restarted_cards[1].valid_driving_seconds, 120u);
    }

    // Invalid adaptive and catalogue snapshots must be rejected transactionally
    // and left untouched on disk for recovery rather than silently overwritten.
    const std::string corrupt_adaptive = "not an EcoDrive learning snapshot\\n";
    {
        std::ofstream output(
            native_path_from_utf8(adaptive_path),
            std::ios::out | std::ios::binary | std::ios::trunc);
        output << corrupt_adaptive;
        CHECK(output.good());
    }
    InputDevice corrupt_adaptive_input;
    Telemetry corrupt_adaptive_telemetry(corrupt_adaptive_input);
    TelemetryTestAccess::load_learning_for_truck(
        corrupt_adaptive_telemetry, profile_key);
    CHECK(!TelemetryTestAccess::adaptive_profile_has_data(
        corrupt_adaptive_telemetry));
    CHECK_EQ(
        TelemetryTestAccess::read_persistence_file(
            corrupt_adaptive_telemetry, adaptive_path),
        corrupt_adaptive);

    const std::string corrupt_catalogue = "not an EcoDrive truck catalogue\\n";
    {
        std::ofstream output(
            native_path_from_utf8(catalogue_path),
            std::ios::out | std::ios::binary | std::ios::trunc);
        output << corrupt_catalogue;
        CHECK(output.good());
    }
    InputDevice corrupt_catalogue_input;
    Telemetry corrupt_catalogue_telemetry(corrupt_catalogue_input);
    TelemetryTestAccess::load_truck_knowledge_catalog(
        corrupt_catalogue_telemetry);
    CHECK(TelemetryTestAccess::truck_knowledge_catalog(
        corrupt_catalogue_telemetry).cards().empty());
    CHECK_EQ(
        TelemetryTestAccess::read_persistence_file(
            corrupt_catalogue_telemetry, catalogue_path),
        corrupt_catalogue);

    std::cerr << "[PROFILE ADMIN] persisted reset snapshots reloaded successfully\n";

    if (!legacy_path.empty())
        CHECK_EQ(TelemetryTestAccess::read_persistence_file(
            telemetry, legacy_path), legacy_sentinel);

    std::error_code export_error;
    std::filesystem::remove_all(
        native_path_from_utf8(collision_directory), export_error);
    export_error.clear();
    std::filesystem::remove_all(
        native_path_from_utf8(export_directory), export_error);
    adaptive_backup.restore();
    catalogue_backup.restore();
    journal_backup.restore();
    legacy_backup.restore();
    input.shutdown();
    std::cerr << "[PROFILE ADMIN] test cleanup complete\n";
}
