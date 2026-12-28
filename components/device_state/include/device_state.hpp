#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "esp_err.h"

namespace device {
    constexpr size_t InputCount = 6;
    constexpr size_t OutputCount = 8;
    constexpr size_t InputPeqBands = 16;
    constexpr size_t OutputPeqBands = 24;
    constexpr size_t InputPeqDefaultBands = 8;
    constexpr size_t OutputPeqDefaultBands = 12;
    constexpr uint8_t InvalidPreset = std::numeric_limits<uint8_t>::max();
    constexpr float ChannelGainMinDb = -80.0f;
    constexpr float ChannelGainMaxDb = 12.0f;
    constexpr float PeqFrequencyMinHz = 10.0f;
    constexpr float PeqFrequencyMaxHz = 20000.0f;
    constexpr float PeqQMin = 0.1f;
    constexpr float PeqQMax = 51.0f;
    constexpr float PeqGainDbMin = -24.0f;
    constexpr float PeqGainDbMax = 24.0f;
    constexpr float PeqDefaultQ = 0.70710678f;
    constexpr float PeqDefaultShelfS = 1.0f;
    constexpr float RoutingGainMin = 0.0f;
    constexpr float RoutingGainMax = 4.0f;
    constexpr uint32_t SampleRate = 48000;

    enum class DeviceError {
        Ok,
        InvalidChannel,
        GainOutOfRange,
        InvalidGain,
        InvalidPeqBand,
        InvalidPeqFrequency,
        PeqFrequencyOutOfRange,
        InvalidPeqQ,
        PeqQOutOfRange,
        InvalidPeqGain,
        PeqGainOutOfRange,
        InvalidPeqFilter,
        MaxPeqBandsReached,
        InvalidPeqShapeParameter,
        InternalError
    };

    enum class FilterType {
        PEAK,
        LOW_SHELF,
        HIGH_SHELF
    };

    struct RoutingMatrix {
        std::array<std::array<float, InputCount>, OutputCount> coefficients{};

        RoutingMatrix() {
            for (auto &output : coefficients) {
                output.fill(0.0f);
            }

            for (size_t i = 0; i < OutputCount; ++i) {
                coefficients[i][i % InputCount] = 1.0f;
            }
        }
    };

    struct PeqBand {
        bool enabled = false;
        float frequency_hz = 1000.0f;
        float gain_db = 0.0f;
        float q_s = 0.707f; // depends on filter type, peaking = q, shelf = s
        FilterType type = FilterType::PEAK;
    };

    enum class ChannelKind {
        Input,
        Output
    };

    struct ChannelTarget {
        ChannelKind kind;
        size_t index;
    };

    template<size_t MaxPeqBandCount, size_t DefaultPeqBandCount>
    struct Peq {
        static_assert(DefaultPeqBandCount <= MaxPeqBandCount);

        static constexpr size_t MaxBands = MaxPeqBandCount;
        static constexpr size_t DefaultBands = DefaultPeqBandCount;

        bool enabled = false;

        size_t band_count = DefaultBands;

        std::array<PeqBand, MaxBands> bands{};
    };

    template<typename PeqType>
    struct ChannelState {
        float gain_db = 0.0f;
        bool muted = false;
        bool inverted = false;

        PeqType peq{};
    };

    struct InputState : ChannelState<Peq<InputPeqBands, InputPeqDefaultBands>> {
    };

    struct OutputState : ChannelState<Peq<OutputPeqBands, OutputPeqDefaultBands>> {
    };

    struct DspConfig {
        std::array<InputState, InputCount> inputs{};
        std::array<OutputState, OutputCount> outputs{};

        RoutingMatrix routing{};
    };

    struct Preset {
        char name[32]{};
        DspConfig config{};
    };

    struct State {
        DspConfig dsp{};

        uint8_t active_preset = InvalidPreset;
        bool preset_modified = false;
    };

    struct MutationResult {
        DeviceError error;
        bool changed;
        uint32_t revision;
    };

    struct PeqBandPatch {
        std::optional<bool> enabled;
        std::optional<float> frequency_hz;
        std::optional<float> q_s;
        std::optional<float> gain_db;
        std::optional<FilterType> type;
    };

    esp_err_t init();
    esp_err_t get_snapshot(State &out, uint32_t &revision);

    MutationResult set_channel_gain(ChannelTarget target, float gain_db);
    MutationResult set_channel_muted(ChannelTarget target, bool muted);
    MutationResult set_channel_inverted(ChannelTarget target, bool inverted);
    MutationResult set_channel_peq_enabled(ChannelTarget target, bool enabled);
    MutationResult set_channel_peq_band(ChannelTarget target, size_t band_index, const PeqBandPatch &patch, PeqBand &band_result);
    MutationResult add_channel_peq_band(ChannelTarget target, PeqBand &band_result, size_t &band_index);
    MutationResult delete_channel_peq_band(ChannelTarget target, size_t band_index);
    MutationResult set_routing_gain(size_t output_index, size_t input_index, float gain);
}
