#include "device_state.hpp"
#include <cmath>
#include <type_traits>
#include <vector>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace device {
    namespace {
        State s_state{};
        uint32_t s_revision = 0;
        SemaphoreHandle_t s_mutex = nullptr;

        MutationResult error_result(const DeviceError error) {
            return {
                .error = error,
                .changed = false,
                .revision = s_revision,
            };
        }

        MutationResult unchanged_result() {
            return {
                .error = DeviceError::Ok,
                .changed = false,
                .revision = s_revision,
            };
        }

        MutationResult changed_result() {
            s_state.preset_modified = true;
            ++s_revision;

            return {
                .error = DeviceError::Ok,
                .changed = true,
                .revision = s_revision,
            };
        }

        float default_peq_shape_parameter(const FilterType type) {
            switch (type) {
                case FilterType::PEAK:
                    return PeqDefaultQ;
                case FilterType::HIGH_SHELF:
                case FilterType::LOW_SHELF:
                    return PeqDefaultShelfS;
            }

            return PeqDefaultQ;
        }


        bool is_valid_peq_shape_parameter(const FilterType type, const float q_s, const float gain_db) {
            if (!std::isfinite(q_s)) {
                return false;
            }

            switch (type) {
                case FilterType::PEAK:
                    return q_s >= PeqQMin && q_s <= PeqQMax;

                case FilterType::LOW_SHELF:
                case FilterType::HIGH_SHELF:
                    if (q_s <= 0.0f || !std::isfinite(gain_db)) {
                        return false;
                    }

                    const double A = std::pow(10.0, static_cast<double>(gain_db) / 40.0);
                    if (!std::isfinite(A) || A <= 0.0) {
                        return false;
                    }

                    const double C = A + 1.0 / A;
                    const double radicand = C * (1.0 / static_cast<double>(q_s) - 1.0) + 2.0;

                    return std::isfinite(radicand) && radicand > 0.0;
            }

            return false;
        }

        template<typename ChannelArray, typename Fn>
        MutationResult with_channel(ChannelArray &channels, size_t index, Fn &&fn) {
            if (index >= channels.size()) {
                return error_result(DeviceError::InvalidChannel);
            }

            return std::forward<Fn>(fn)(channels[index]);
        }

        class StateLock {
        public:
            StateLock() {
                locked_ = s_mutex != nullptr && xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE;
            }

            ~StateLock() {
                if (locked_) {
                    xSemaphoreGive(s_mutex);
                }
            }

            [[nodiscard]] bool locked() const {
                return locked_;
            }

            StateLock(const StateLock &) = delete;

            StateLock &operator=(const StateLock &) = delete;

        private:
            bool locked_ = false;
        };

        template<typename Fn>
        MutationResult with_channel(ChannelTarget target, Fn &&fn) {
            StateLock lock;

            if (!lock.locked()) {
                return {.error = DeviceError::InternalError, .changed = false, .revision = 0};
            }

            switch (target.kind) {
                case ChannelKind::Input:
                    return with_channel(s_state.dsp.inputs, target.index, std::forward<Fn>(fn));

                case ChannelKind::Output:
                    return with_channel(s_state.dsp.outputs, target.index, std::forward<Fn>(fn));
            }

            return error_result(DeviceError::InvalidChannel);
        }
    }

    esp_err_t init() {
        if (s_mutex != nullptr) {
            return ESP_OK;
        }

        s_mutex = xSemaphoreCreateMutex();

        return s_mutex ? ESP_OK : ESP_ERR_NO_MEM;
    }

    esp_err_t get_snapshot(State &out, uint32_t &revision) {
        StateLock lock;

        if (!lock.locked()) {
            return ESP_ERR_INVALID_STATE;
        }

        out = s_state;
        revision = s_revision;

        return ESP_OK;
    }

    MutationResult set_channel_gain(const ChannelTarget target, const float gain_db) {
        return with_channel(target, [gain_db](auto &channel) {
            if (!std::isfinite(gain_db)) {
                return error_result(DeviceError::InvalidGain);
            }

            if (gain_db < ChannelGainMinDb || gain_db > ChannelGainMaxDb) {
                return error_result(DeviceError::GainOutOfRange);
            }

            if (channel.gain_db == gain_db) {
                return unchanged_result();
            }

            channel.gain_db = gain_db;

            return changed_result();
        });
    }

    MutationResult set_channel_muted(const ChannelTarget target, const bool muted) {
        return with_channel(target, [muted](auto &channel) {
            if (channel.muted == muted) {
                return unchanged_result();
            }

            channel.muted = muted;

            return changed_result();
        });
    }

    MutationResult set_channel_inverted(const ChannelTarget target, const bool inverted) {
        return with_channel(target, [inverted](auto &channel) {
            if (channel.inverted == inverted) {
                return unchanged_result();
            }

            channel.inverted = inverted;

            return changed_result();
        });
    }

    MutationResult set_channel_peq_enabled(const ChannelTarget target, const bool enabled) {
        return with_channel(target, [enabled](auto &channel) {
            if (channel.peq.enabled == enabled) {
                return unchanged_result();
            }

            channel.peq.enabled = enabled;

            return changed_result();
        });
    }

    MutationResult set_channel_peq_band(const ChannelTarget target, size_t band_index, const PeqBandPatch &patch,
                                        PeqBand &band_result) {
        return with_channel(target, [&](auto &channel) {
            if (band_index >= channel.peq.bands.size()) {
                return error_result(DeviceError::InvalidPeqBand);
            }

            auto &band = channel.peq.bands[band_index];

            if (patch.frequency_hz) {
                if (!std::isfinite(*patch.frequency_hz)) {
                    return error_result(DeviceError::InvalidPeqFrequency);
                }

                if (*patch.frequency_hz < PeqFrequencyMinHz || *patch.frequency_hz > PeqFrequencyMaxHz) {
                    return error_result(DeviceError::PeqFrequencyOutOfRange);
                }
            }

            if (patch.gain_db) {
                if (!std::isfinite(*patch.gain_db)) {
                    return error_result(DeviceError::InvalidPeqGain);
                }

                if (*patch.gain_db < PeqGainDbMin || *patch.gain_db > PeqGainDbMax) {
                    return error_result(DeviceError::PeqGainOutOfRange);
                }
            }

            const auto new_type = patch.type.value_or(band.type);

            const bool type_changed = new_type != band.type;

            const float default_q_s = type_changed ? default_peq_shape_parameter(new_type) : band.q_s;
            const float new_q_s = patch.q_s.value_or(default_q_s);

            const float new_gain_db = patch.gain_db.value_or(band.gain_db);
            if (!is_valid_peq_shape_parameter(new_type, new_q_s, new_gain_db)) {
                return error_result(DeviceError::InvalidPeqShapeParameter);
            }

            bool changed = false;

            auto set_if_changed = [&](auto &dst, const auto &value) {
                if (value && dst != *value) {
                    dst = *value;
                    changed = true;
                }
            };

            set_if_changed(band.enabled, patch.enabled);
            set_if_changed(band.frequency_hz, patch.frequency_hz);
            set_if_changed(band.gain_db, patch.gain_db);
            set_if_changed(band.type, patch.type);

            if (band.q_s != new_q_s) {
                band.q_s = new_q_s;
                changed = true;
            }

            band_result = band;

            return changed ? changed_result() : unchanged_result();
        });
    }

    MutationResult add_channel_peq_band(ChannelTarget target, PeqBand &band_result, size_t &band_index) {
        return with_channel(target, [&](auto &channel) {
            auto &peq = channel.peq;

            if (peq.band_count >= std::remove_reference_t<decltype(peq)>::MaxBands) {
                return error_result(DeviceError::MaxPeqBandsReached);
            }

            band_index = peq.band_count;

            peq.bands[band_index] = PeqBand{};
            peq.bands[band_index].enabled = true;
            ++peq.band_count;

            band_result = peq.bands[band_index];

            return changed_result();
        });
    }

    MutationResult delete_channel_peq_band(ChannelTarget target, size_t band_index) {
        return with_channel(target, [&](auto &channel) {
            auto &peq = channel.peq;

            if (band_index >= peq.band_count) {
                return error_result(DeviceError::InvalidPeqBand);
            }

            for (size_t i = band_index; i + 1 < peq.band_count; ++i) {
                peq.bands[i] = peq.bands[i + 1];
            }

            --peq.band_count;

            peq.bands[peq.band_count] = PeqBand{};

            return changed_result();
        });
    }

    MutationResult set_routing_gain(const size_t output_index, const size_t input_index, const float gain) {
        StateLock lock;

        if (!lock.locked()) {
            return {.error = DeviceError::InternalError, .changed = false, .revision = 0};
        }

        if (output_index >= OutputCount || input_index >= InputCount) return error_result(DeviceError::InvalidChannel);
        if (!std::isfinite(gain)) return error_result(DeviceError::InvalidGain);
        if (gain < RoutingGainMin || gain > RoutingGainMax) return error_result(DeviceError::GainOutOfRange);

        auto &coefficient = s_state.dsp.routing.coefficients[output_index][input_index];

        if (coefficient == gain) {
            return unchanged_result();
        }

        coefficient = gain;

        return changed_result();
    }
}
