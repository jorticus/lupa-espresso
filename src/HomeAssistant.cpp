#include "HomeAssistant.h"
#include <hacomponent.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ESPmDNS.h>
#include "secrets.h"
#include "UI.h"
#include "SensorSampler.h"
#include "StateMachine.h"
#include "IO.h"
#include "config.h"
#include "BrewControl.h"
#include "MqttParamManager.h"
#include "Debug.h"
#include <lwip/dns.h>
#include <NetworkManager.h>

/// @brief MQTT connection timeout.
/// Must be less than the watchdog timer!!
const int NET_CONNECT_TIMEOUT_SEC = 2;

const int NET_RECONNECT_INTERVAL_MS = 3000;

// version.py
extern const char* GEN_BUILD_VERSION;

extern Stream& Debug;

WiFiClient net;
//WiFiClientSecure net;

PubSubClient client(net);
ComponentContext context(client);

const unsigned long sensor_sample_interval_ms = 5000;
const unsigned long slow_sensor_sample_interval = 60*1000; // 1 min
const unsigned long power_sample_interval_ms = 10*1000;

static bool isInitialized = false;

HAAvailabilityComponent availability(context);

HAComponent<Component::Switch> switch_power(context, 
    "power", 
    "Power", 
    State::setPowerControl, // Callback
    "mdi:coffee"
);

HAComponent<Component::Sensor> sensor_temperature(context, 
    "boiler_t", 
    "HX Temperature",
    sensor_sample_interval_ms, 
    0.0f, 
    SensorClass::Temperature
);

HAComponent<Component::Sensor> sensor_boiler_temperature(context,
    "steam_boiler_t",
    "Steam Boiler Temperature",
    sensor_sample_interval_ms,
    0.0f,
    SensorClass::Temperature
);

HAComponent<Component::Sensor> sensor_pressure(context, 
    "pressure", 
    "Grouphead Pressure", 
    sensor_sample_interval_ms, 
    0.0f, 
    SensorClass::Pressure
);

HAComponent<Component::BinarySensor> sensor_isbrewing(context, 
    "is_brewing", 
    "Is Brewing", 
    BinarySensorClass::Undefined, 
    "mdi:coffee-to-go"
);

HAComponent<Component::Sensor> sensor_power(context,
    "boiler_w",
    "Boiler Watts",
    power_sample_interval_ms,
    0.0f,
    SensorClass::Power
);

HAComponent<Component::Select> select_profile(context,
    "profile",
    "Brew Profile",
    BrewControl::setProfile, // Callback
    {},
    "mdi:chart-sankey"
);

HAComponent<Component::Number> cfg_pressure(context,
    "target_pressure",
    "Brew Pressure",
    "lupa/config/brew/pressure", // Backed by MqttParamManager
    InputRange { 2.0f, 12.0f, 0.5f, "Bar" }
);

HAComponent<Component::Number> cfg_flowrate(context,
    "target_flowrate",
    "Brew Flow Rate",
    "lupa/config/brew/flow", // Backed by MqttParamManager
    InputRange { 0.1f, 1.0f, 0.1f, "mL/s" }
);

HAComponent<Component::Number> cfg_temperature(context,
    "target_temp",
    "HX Temperature Target",
    "lupa/config/brew/boiler_temp", // Backed by MqttParamManager
    InputRange { 100.0f, 125.0f, 1.0f, "°C" }
);

// ---- Barista virtual sensors derived from the adaptive control loop ----
// Last completed shot values; the /ws dashboard remains the real-time view.
HAComponent<Component::Sensor> sensor_puck_resistance(context,
    "puck_resistance", "Puck Resistance", sensor_sample_interval_ms, 0.0f,
    SensorClass::Undefined, "mdi:coffee");
HAComponent<Component::Sensor> sensor_pump_effort(context,
    "pump_effort", "Pump Effort", sensor_sample_interval_ms, 0.0f,
    SensorClass::Undefined, "mdi:gauge");
// Per-shot summary (updated once a shot completes):
HAComponent<Component::Sensor> sensor_last_shot_time(context,
    "last_shot_time", "Last Shot Time", slow_sensor_sample_interval, 0.0f,
    SensorClass::Undefined, "mdi:timer");
HAComponent<Component::Sensor> sensor_last_shot_volume(context,
    "last_shot_volume", "Last Shot Volume", slow_sensor_sample_interval, 0.0f,
    SensorClass::Undefined, "mdi:cup-water");
HAComponent<Component::Sensor> sensor_last_shot_peak(context,
    "last_shot_peak_pressure", "Last Shot Peak Pressure", slow_sensor_sample_interval, 0.0f,
    SensorClass::Pressure, "mdi:gauge-full");
HAComponent<Component::Sensor> sensor_last_shot_avg(context,
    "last_shot_avg_pressure", "Last Shot Avg Pressure", slow_sensor_sample_interval, 0.0f,
    SensorClass::Pressure, "mdi:gauge");
HAComponent<Component::Sensor> sensor_last_puck_resistance(context,
    "last_puck_resistance", "Last Shot Puck Resistance", slow_sensor_sample_interval, 0.0f,
    SensorClass::Undefined, "mdi:coffee-outline");
HAComponent<Component::Sensor> sensor_last_preinfuse(context,
    "last_preinfuse_time", "Last Preinfusion Time", slow_sensor_sample_interval, 0.0f,
    SensorClass::Undefined, "mdi:timer-sand");

void onMessageReceived(char* topic, byte* payload, unsigned int length) {
    String topic_s(topic);
    String payload_s((const char*)payload, length);

    Debug.print("MQTT "); Debug.println(topic_s);

    if (MqttParam::handleUpdate(topic_s, payload_s)) {
        return;
    }

    HAComponentManager::onMessageReceived(topic, payload, length);
}

void HomeAssistant::init() {
    static String mac = WiFi.macAddress();
    context.mac_address = mac.c_str();
    context.device_name = secrets::device_name;
    context.fw_version = GEN_BUILD_VERSION;
    
    context.manufacturer = "ViscTronics";
    context.friendly_name = "LUPA Espresso";
    context.model = "VBM Domobar Junior";

    HAComponentManager::initializeAll();

    // For SSL
    //net.setCACert(secrets::ca_root_cert);
    //net.setInsecure();

    client.setBufferSize(HA_MQTT_MAX_PACKET_SIZE);
    client.setServer(secrets::mqtt_server, secrets::mqtt_port);

    client.setCallback(onMessageReceived);

    // Populate the HA selector exclusively from BrewControl's canonical supported-profile list.
    select_profile.addOptions(BrewControl::getAvailableProfiles());

    isInitialized = true;
}

void reportState() {
    if (!isInitialized)
        return;

    // State changed, report it...
    auto state = State::getState();
    
    // Don't report state on transition to sleep,
    // as that causes a bounce back call to State::setPowerControl(true),
    // which in turn bumps the state back to Preheat.
    if (state != State::MachineState::Sleep) {
        switch_power.setState((state != State::MachineState::Off));
    }

    // cfg_pressure.setState(...)
    // select_profile.reportState();

    sensor_isbrewing.reportState((state == State::MachineState::Brewing));
}

void onConnect() {
    // Publish all components to HomeAssistant, and subscribe to any required topics
    HAComponentManager::publishConfigAll();

    // Publish parameters to MQTT, and subscribe for change notifications
    MqttParam::publish();
}

#include <esp_task_wdt.h>
const uint32_t WDT_TIMEOUT_SEC = 4;

#if 0 // TODO: Migrate to Arduino 3.x
static EventGroupHandle_t _arduino_event_group = NULL;

static void wifi_dns_found_callback(const char *name, const ip_addr_t *ipaddr, void *callback_arg)
{
    if (ipaddr) {
        (*reinterpret_cast<IPAddress*>(callback_arg)) = ipaddr->u_addr.ip4.addr;
    }
    xEventGroupSetBits(_arduino_event_group, WIFI_DNS_DONE_BIT);
}
#endif

#if 0 // TODO: Migrate to Arduino 3.x
/// @brief Resolve a hostname by querying DNS, with timeout
/// @details Reimplementation of WiFiGeneric::hostByName that lets you specify a timeout
/// @param hostname Hostname to query
/// @param result IP address of the hostname
/// @param timeout_ms Timeout, in milliseconds
/// @return True if DNS query was successful
static bool hostByName(const char* hostname, IPAddress& result, uint32_t timeout_ms = 1000) {
    if (!result.fromString(hostname)) {
        ip_addr_t addr;
        result = static_cast<uint32_t>(0);

        if (!_arduino_event_group) {
            _arduino_event_group = xEventGroupCreate();
            xEventGroupSetBits(_arduino_event_group, WIFI_DNS_IDLE_BIT);
        }

        xEventGroupWaitBits(
            _arduino_event_group, 
            WIFI_DNS_IDLE_BIT,
            pdFALSE,
            pdTRUE,
            timeout_ms / portTICK_PERIOD_MS);

        xEventGroupClearBits(_arduino_event_group, WIFI_DNS_IDLE_BIT | WIFI_DNS_DONE_BIT);

        err_t err = dns_gethostbyname(hostname, &addr, &wifi_dns_found_callback, &result);
        if (err == ERR_OK && addr.u_addr.ip4.addr) {
            result = addr.u_addr.ip4.addr;
        } else if (err == ERR_INPROGRESS) {
            xEventGroupWaitBits(
                _arduino_event_group, 
                WIFI_DNS_DONE_BIT,
                pdFALSE,
                pdTRUE,
                timeout_ms / portTICK_PERIOD_MS );

            xEventGroupClearBits(_arduino_event_group, WIFI_DNS_DONE_BIT);
            xEventGroupSetBits(_arduino_event_group, WIFI_DNS_IDLE_BIT);

            if ((uint32_t)result == 0) {
                Debug.println("ERROR: DNS lookup timeout");
            }
        }
    }

    return (uint32_t)result != 0;
}
#endif

void HomeAssistant::process() {
    static unsigned long t_last = 0;
    static unsigned long t_last_connect = 0;
    static State::MachineState last_ui_state = State::MachineState::Init;

    if (!isInitialized)
        return;

    if (!client.connected()) {
        // Throttle reconnection attempts
        if ((millis() - t_last_connect) > NET_RECONNECT_INTERVAL_MS) {
            net.stop();
            Debug.printf("Connecting to MQTT @ %s:%d\n", secrets::mqtt_server, secrets::mqtt_port);

            // Perform DNS lookup, returning immediately if address was not found.
            // This prevents blocking of the main task if the server is not available.
            // If the server is available, the next iteration of the loop should pick up the cached value immediately.
            IPAddress host_addr;
            // if (hostByName(secrets::mqtt_server, host_addr, 0)) {
            if (Network.hostByName(secrets::mqtt_server, host_addr)) {
                // esp_task_wdt_reset();

                Debug.println("DNS lookup succeeded");
                // Connect WiFi client with timeout
                // NOTE: This may block the task for up to the timeout.
                // For best results it would be beneficial to figure out how to do this asynchronously...
                net.setTimeout(NET_CONNECT_TIMEOUT_SEC);
                int r = net.connect(host_addr, secrets::mqtt_port);
                if (r && net.connected()) {
                    // esp_task_wdt_reset();
                    
                    Debug.println("MQTT server socket connected");
                    // The socket is now connected, try to establish an MQTT connection.
                    // This may also introduce a delay for up to the timeout, but should only occur once on startup.
                    // Note: The timeout below is for the MQTT connection itself, not the underlying socket. 
                    client.setSocketTimeout(NET_CONNECT_TIMEOUT_SEC);
                    bool connected = HAComponentManager::connectClientWithAvailability(client, 
                        secrets::device_name, 
                        secrets::mqtt_username, 
                        secrets::mqtt_password);

                    // esp_task_wdt_reset();

                    if (connected) {
                        Debug.println("MQTT connected, publishing config...");
                        onConnect();
                        reportState();
                    }
                }
            }
            
            t_last_connect = millis();
        }
    }
    else {
        auto state = State::getState();
        if (state != last_ui_state) {
            last_ui_state = state;

            reportState();
        }

        // Use fast report rate when on, slow report rate when off
        auto interval = (state != State::MachineState::Off) ?
            sensor_sample_interval_ms : 
            slow_sensor_sample_interval;

        if ((millis() - t_last) >= interval) {
            t_last = millis();

            // Report RTD1/HX and RTD2/steam-boiler temperatures independently.
            if (SensorSampler::isHxTemperatureValid()) {
                auto t = SensorSampler::getHxTemperature();
                sensor_temperature.update(t);
            }
            if (SensorSampler::isBoilerTemperatureValid()) {
                sensor_boiler_temperature.update(
                    SensorSampler::getBoilerTemperature());
            }

            // Report current grouphead pressure to HA
            if (SensorSampler::isPressureValid()) {
                auto p = SensorSampler::getPressure();
                sensor_pressure.update(p);
            }

            // Estimate boiler power and report to HA
            float estimated_power = IO::getHeatPower() * CONFIG_BOILER_FULL_POWER_WATTS;
            if (estimated_power > CONFIG_BOILER_FULL_POWER_WATTS) 
                estimated_power = CONFIG_BOILER_FULL_POWER_WATTS;
            else if (estimated_power < 0.0f) 
                estimated_power = 0.0f;
            sensor_power.update(estimated_power);

            const auto shot = BrewControl::getLastShotSummary();
            if (shot.valid) {
                sensor_puck_resistance.update(shot.avg_conductance);
                sensor_pump_effort.update(shot.avg_pump_effort_pct);
                sensor_last_shot_time.update(shot.duration_s);
                sensor_last_shot_volume.update(shot.volume_ml);
                sensor_last_shot_peak.update(shot.peak_pressure_bar);
                sensor_last_shot_avg.update(shot.avg_pressure_bar);
                sensor_last_puck_resistance.update(shot.avg_conductance);
                sensor_last_preinfuse.update(shot.preinfuse_s);
            }
        }
    }

    client.loop();
}

void HomeAssistant::publishData(const char* topic, const char* payload) {
    client.publish(topic, payload);
}
