/**
 * gcs_main.cpp
 * ============
 * Point d'entree du visualiseur Qt6.
 *
 * Compilation (depuis src/visualization/) :
 *   mkdir build && cd build
 *   cmake .. -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
 *   cmake --build .
 *   .\autopilot_gcs.exe
 *
 * Le GCS ecoute sur UDP :9999.
 * Les donnees arrivent du plant_node via SilFrame TELEMETRY.
 */

#include <QApplication>
#include "SilDataModel.hpp"
#include "UdpReceiver.hpp"
#include "MainWindow.hpp"

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);

    app.setApplicationName("Autopilot SIL GCS");
    app.setApplicationVersion("1.0");

    // Modele de donnees partage
    sil::visualization::SilDataModel model;

    // Injecter quelques waypoints par defaut (remplaces par UDP en production)
    model.waypoints = {
        {  0.0,  0.0, 0, false, true},
        {100.0, 15.0, 1, false, true},
        {200.0, 22.0, 2, true,  false},
        {350.0, 25.0, 3, false, false},
        {500.0, 18.0, 4, false, false},
    };
    model.wp_total    = 5;
    model.mission_state = "ACTIVE";
    model.guidance_law  = "PurePursuit";

    model.gps_status = {"GPS", "σ = 2.0 m",
                        sil::visualization::SensorStatus::State::OK,
                        2.0};
    model.imu_status = {"IMU", "bias = 0.00 m/s²",
                        sil::visualization::SensorStatus::State::OK,
                        0.0};
    model.alt_status = {"Altimeter", "σ = 0.3 m",
                        sil::visualization::SensorStatus::State::OK,
                        0.3};

    model.wind_vx   = 3.0;
    model.turb_std  = 0.15;
    model.hz_plant  = 100.0;
    model.hz_ekf    = 100.0;

    model.addLog("INFO", "SIL platform started · plant=100Hz · udp=:9999");
    model.addLog("INFO", "WaypointManager: 5 waypoints loaded");

    // Recepteur UDP
    sil::visualization::UdpReceiver receiver(&model, 9999);
    if (!receiver.start()) {
        model.addLog("WARN", "UDP :9999 non disponible — mode demo");
    } else {
        model.addLog("INFO", "UDP receiver started on :9999");
    }

    // Fenetre principale
    sil::visualization::MainWindow window(&model);
    window.show();

    return app.exec();
}