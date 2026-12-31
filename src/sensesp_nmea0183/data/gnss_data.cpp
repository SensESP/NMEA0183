#include "gnss_data.h"

#include "sensesp.h"
#include "sensesp/signalk/signalk_output.h"
#include "sensesp/types/nullable.h"

namespace sensesp::nmea0183 {

bool convertToJson(const GNSSSystem& value, JsonVariant& dst) {
  switch (value) {
    case GNSSSystem::gps:
      dst.set("GPS");
      break;
    case GNSSSystem::glonass:
      dst.set("GLONASS");
      break;
    case GNSSSystem::galileo:
      dst.set("Galileo");
      break;
    case GNSSSystem::beidou:
      dst.set("Beidou");
      break;
    case GNSSSystem::qzss:
      dst.set("QZSS");
      break;
    case GNSSSystem::sbas:
      dst.set("SBAS");
      break;
    case GNSSSystem::irnss:
      dst.set("IRNSS");
      break;
    default:
      dst.set("Unknown");
      break;
  }
  return true;
}

bool convertToJson(const GNSSSatellite& value, JsonVariant& dst) {
  JsonObject obj = dst.to<JsonObject>();
  obj["system"] = value.system;
  obj["id"] = value.id;
  obj["elevation"] = value.elevation;
  obj["azimuth"] = value.azimuth;
  obj["snr"] = value.snr;
  obj["signal"] = value.signal;
  return true;
}

static Nullable<float> angle_in_radians(const Nullable<float>& degrees) {
  return degrees.is_valid() ? degrees.value() * DEG_TO_RAD
                            : Nullable<float>::invalid();
}

void SKSatellitesInView::as_signalk_json(JsonDocument& doc) {
  doc["path"] = get_sk_path();
  JsonObject value = doc["value"].to<JsonObject>();
  JsonArray satellites = value["satellites"].to<JsonArray>();
  GNSSSystem system = GNSSSystem::unknown;
  size_t count = 0;
  for (const auto& sat : get()) {
    // Some receivers pad the last GSV sentence with empty blocks.
    if (sat.id == Nullable<int>::invalid()) {
      continue;
    }

    if (count == 0) {
      system = sat.system;
    } else if (system != sat.system) {
      system = GNSSSystem::unknown;
    }
    ++count;

    JsonObject item = satellites.add<JsonObject>();
    item["id"] = sat.id;
    item["elevation"] = angle_in_radians(sat.elevation);
    item["azimuth"] = angle_in_radians(sat.azimuth);
    item["SNR"] = Nullable<int>(sat.snr);
    // The same ID can appear on multiple systems or signals.
    item["system"] = sat.system;
    item["signal"] = sat.signal;
  }
  value["count"] = count;

  // A merged cycle need not have a single Signal K constellation label.
  if (system == GNSSSystem::galileo) {
    value["gnss"] = "GALILEO";
  } else if (system == GNSSSystem::beidou) {
    value["gnss"] = "BEIDOU";
  } else if (system != GNSSSystem::unknown) {
    value["gnss"] = system;
  }
}

}  // namespace sensesp::nmea0183
