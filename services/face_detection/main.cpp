
#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/face.hpp>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <map>
#include <limits>
#include <chrono>
#include <iomanip>
#include <deque>
#include <numeric>

#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <cstdint>

#include <mosquitto.h>

namespace fs = std::filesystem;

void onMqttConnect(mosquitto* client, void* userdata, int rc) {
    if (rc == 0) {
        std::cout << "[MQTT] Connected to Core IoT!\n";
    } else {
        std::cerr << "[MQTT] Connection rejected. Code: "
                  << rc << '\n';
    }
}

void onMqttDisconnect(
    mosquitto* client,
    void* userdata,
    int rc
) {
    std::cerr << "[MQTT] Disconnected. Code: "
              << rc << '\n';
}

const std::string YUNET =
    "models/face_detection_yunet_2023mar.onnx";
const std::string SFACE =
    "models/face_recognition_sface_2021dec.onnx";

const std::string DATABASE = "known_faces";

// Conservative starting threshold; calibrate with your own data.
constexpr double MATCH_THRESHOLD = 0.45;

struct Person {
    std::string name;
    cv::Mat feature;
};

bool validName(const std::string& name) {
    if (name.empty() || name.size() > 50) return false;

    return std::all_of(name.begin(), name.end(),
        [](unsigned char c) {
            return (c >= 'a' && c <= 'z') ||
                   (c >= 'A' && c <= 'Z') ||
                   (c >= '0' && c <= '9') ||
                   c == '_' || c == '-';
        });
}

std::vector<Person> loadPeople() {
    std::vector<Person> people;

    fs::create_directories(DATABASE);

    for (const auto& entry : fs::directory_iterator(DATABASE)) {
        if (!entry.is_regular_file() ||
            entry.path().extension() != ".yml")
            continue;

        cv::FileStorage file(
            entry.path().string(), cv::FileStorage::READ
        );

        if (!file.isOpened()) continue;

        cv::Mat feature;
        file["feature"] >> feature;
        file.release();

        if (feature.empty() ||
            feature.type() != CV_32F ||
            feature.total() != 128)
            continue;

        std::string sampleName = entry.path().stem().string();

        if (sampleName == "Hien" ||
            sampleName.rfind("Hien_", 0) == 0) {

            people.push_back({
                "Hien",
                feature.reshape(1, 1).clone()
            });
        }
    }

    return people;
}

struct FaceTrack {
    int id = 0;
    cv::Rect box;
    int consecutiveMatches = 0;
    int missedFrames = 0;
    bool confirmed = false;
    bool eventSent = false;
};

std::map<int, FaceTrack> tracks;
int nextTrackId = 1;

constexpr int REQUIRED_MATCHES = 5;
constexpr int MAX_MISSED_FRAMES = 10;

double calculateIoU(const cv::Rect& a, const cv::Rect& b) {
    cv::Rect intersection = a & b;

    double intersectionArea = intersection.area();
    double unionArea = a.area() + b.area() - intersectionArea;

    return unionArea > 0.0
        ? intersectionArea / unionArea
        : 0.0;
}

class AsyncCamera {
private:
    using Clock = std::chrono::steady_clock;

    cv::VideoCapture& camera;
    std::thread worker;
    std::mutex mtx;
    std::condition_variable cv;

    cv::Mat latestFrame;
    Clock::time_point latestTime;

    uint64_t sequence = 0;
    double latestReadMs = 0.0;

    std::atomic<bool> stopping{false};
    bool finished = false;

    void captureLoop() {
        while (!stopping.load()) {
            cv::Mat captured;

            auto start = Clock::now();
            bool ok = camera.read(captured);
            auto end = Clock::now();

            if (!ok || captured.empty())
                break;

            double readMs =
                std::chrono::duration<double, std::milli>(
                    end - start
                ).count();

            {
                std::lock_guard<std::mutex> lock(mtx);

                // Only keep the newest frame.
                latestFrame = captured.clone();
                latestTime = end;
                latestReadMs = readMs;
                ++sequence;
            }

            cv.notify_one();
        }

        {
            std::lock_guard<std::mutex> lock(mtx);
            finished = true;
        }

        cv.notify_all();
    }

public:
    explicit AsyncCamera(cv::VideoCapture& source)
        : camera(source) {
        worker = std::thread(
            &AsyncCamera::captureLoop, this
        );
    }

    AsyncCamera(const AsyncCamera&) = delete;
    AsyncCamera& operator=(const AsyncCamera&) = delete;

    ~AsyncCamera() {
        stopping.store(true);
        cv.notify_all();

        if (worker.joinable())
            worker.join();
    }

    bool getNext(
        uint64_t& lastSequence,
        cv::Mat& frame,
        double& readMs,
        double& ageMs,
        uint64_t& skipped
    ) {
        std::unique_lock<std::mutex> lock(mtx);

        bool ready = cv.wait_for(
            lock,
            std::chrono::milliseconds(1000),
            [&] {
                return sequence > lastSequence ||
                       finished ||
                       stopping.load();
            }
        );

        if (!ready || sequence <= lastSequence)
            return false;

        skipped = sequence - lastSequence - 1;
        lastSequence = sequence;

        frame = latestFrame.clone();
        readMs = latestReadMs;

        ageMs =
            std::chrono::duration<double, std::milli>(
                Clock::now() - latestTime
            ).count();

        return true;
    }

    bool hasFinished() {
        std::lock_guard<std::mutex> lock(mtx);
        return finished;
    }
};

int main(int argc, char** argv) {
    const char* url = std::getenv("CAMERA_URL");

    if (!url) {
        std::cerr << "CAMERA_URL not set\n";
        return 1;
    }

    bool enrolling = argc == 3 &&
                     std::string(argv[1]) == "--enroll";

    if (argc != 1 && !enrolling) {
        std::cerr << "Usage:\n"
                  << "  face_detection\n"
                  << "  face_detection --enroll NAME\n";
        return 1;
    }

    std::string newName = enrolling ? argv[2] : "";

    if (enrolling && !validName(newName)) {
        std::cerr << "Use letters, digits, _ or - for NAME\n";
        return 1;
    }

    int mqttInitResult = mosquitto_lib_init();

    if (mqttInitResult != MOSQ_ERR_SUCCESS) {
        std::cerr << "MQTT library initialization failed\n";
        return 1;
    }

    mosquitto* mqttClient = mosquitto_new("SmartHomeFaceDetection", true, nullptr);

    if (mqttClient == nullptr) {
        std::cerr << "Cannot create MQTT client\n";
        mosquitto_lib_cleanup();
        return 1;
    }

    const char* token = std::getenv("COREIOT_TOKEN");

    if (token == nullptr || token[0] == '\0') {
        std::cerr << "COREIOT_TOKEN not set\n";

        mosquitto_destroy(mqttClient);
        mosquitto_lib_cleanup();
        return 1;
    }

    int authResult = mosquitto_username_pw_set(
        mqttClient,
        token,
        nullptr
    );

    if (authResult != MOSQ_ERR_SUCCESS) {
        std::cerr << "MQTT authentication setup failed\n";

        mosquitto_destroy(mqttClient);
        mosquitto_lib_cleanup();
        return 1;
    }

    mosquitto_connect_callback_set(
        mqttClient,
        onMqttConnect
    );

    mosquitto_disconnect_callback_set(
        mqttClient,
        onMqttDisconnect
    );

    mosquitto_reconnect_delay_set(
        mqttClient,
        2,
        30,
        true
    );

    int connectResult = mosquitto_connect_async(
        mqttClient,
        "app.coreiot.io",
        1883,
        60
    );

    if (connectResult != MOSQ_ERR_SUCCESS) {
        std::cerr << "Cannot start MQTT connection\n";

        mosquitto_destroy(mqttClient);
        mosquitto_lib_cleanup();
        return 1;
    }

    int loopResult = mosquitto_loop_start(mqttClient);

    if (loopResult != MOSQ_ERR_SUCCESS) {
        std::cerr << "Cannot start MQTT network loop\n";

        mosquitto_destroy(mqttClient);
        mosquitto_lib_cleanup();
        return 1;
    }

    std::cout << "[MQTT] Connection started\n";

    // Lưu trạng thái kết thúc chương trình
    int exitCode = 0;

    try {
        auto detector = cv::FaceDetectorYN::create(
            YUNET, "", cv::Size(320, 320),
            0.6f, 0.3f, 5000
        );

        auto recognizer = cv::FaceRecognizerSF::create(
            SFACE, ""
        );

        auto people = loadPeople();

        std::cout << "Registered people: "
                  << people.size() << '\n';

        std::cerr << "Connecting to camera...\n";

        cv::VideoCapture camera(url, cv::CAP_FFMPEG);

        if (!camera.isOpened()) {
            std::cerr << "Cannot open camera\n";
            return 1;
        }

        std::cout << "Camera connected!\n";

        if (enrolling)
            std::cout << "Press E to enroll: "
                      << newName << '\n';

        AsyncCamera asyncCamera(camera);

        uint64_t lastSequence = 0;
        uint64_t totalSkipped = 0;
        double totalFrameAgeMs = 0.0;

        cv::Mat frame, faces;

        // ===== PERFORMANCE MEASUREMENT =====
        using Clock = std::chrono::steady_clock;

        double totalCameraMs = 0.0;
        double totalYuNetMs = 0.0;
        double totalSFaceMs = 0.0;
        int measuredFrames = 0;
        uint64_t reportSkipped = 0;

        auto milliseconds = [](Clock::time_point start,
                            Clock::time_point end) {
            return std::chrono::duration<double, std::milli>(
                end - start
            ).count();
        };

        // ===== FPS =====
        auto previousTime = Clock::now();

        std::deque<double> frameTimes;
        constexpr size_t FPS_WINDOW = 30;

        using EventClock = std::chrono::steady_clock;

        auto lastHienEvent = EventClock::now()
            - std::chrono::seconds(10);

        constexpr auto EVENT_COOLDOWN =
            std::chrono::seconds(5);

        // ===== CAMERA LOOP =====
        while (true) {
            double cameraMs = 0.0;
            double frameAgeMs = 0.0;
            uint64_t skipped = 0;

            bool gotFrame = asyncCamera.getNext(
                lastSequence,
                frame,
                cameraMs,
                frameAgeMs,
                skipped
            );

            if (!gotFrame) {
                if (asyncCamera.hasFinished()) {
                    std::cerr << "Camera stream ended\n";
                    break;
                }

                int key = cv::waitKey(1) & 0xFF;
                if (key == 'q' || key == 27)
                    break;

                continue;
            }

            totalSkipped += skipped;
            totalFrameAgeMs += frameAgeMs;
            reportSkipped += skipped;

            cv::resize(frame, frame, cv::Size(640, 480));

            auto yunetStart = Clock::now();

            detector->setInputSize(frame.size());
            detector->detect(frame, faces);

            double yunetMs = milliseconds(
                yunetStart, Clock::now()
            );

            // Mark existing tracks as unmatched this frame.
            std::vector<int> matchedTrackIds;

            double sfaceMs = 0.0;

            std::vector<cv::Mat> currentFeatures;

            for (int i = 0; i < faces.rows; ++i) {
                cv::Mat face = faces.row(i);
                cv::Mat aligned, feature;

                auto sfaceStart = Clock::now();

                recognizer->alignCrop(frame, face, aligned);
                recognizer->feature(aligned, feature);

                sfaceMs += milliseconds(
                    sfaceStart, Clock::now()
                );
                feature = feature.reshape(1, 1).clone();

                currentFeatures.push_back(feature.clone());

                int x = static_cast<int>(faces.at<float>(i, 0));
                int y = static_cast<int>(faces.at<float>(i, 1));
                int w = static_cast<int>(faces.at<float>(i, 2));
                int h = static_cast<int>(faces.at<float>(i, 3));

                cv::Rect box(x, y, w, h);
                box &= cv::Rect(0, 0, frame.cols, frame.rows);

                if (box.empty()) continue;

                // Find closest existing track by bounding-box overlap.
                int trackId = -1;
                double bestIoU = 0.3;

                for (auto& [id, track] : tracks) {
                    if (std::find(matchedTrackIds.begin(),
                                matchedTrackIds.end(), id)
                        != matchedTrackIds.end())
                        continue;

                    double overlap = calculateIoU(box, track.box);

                    if (overlap > bestIoU) {
                        bestIoU = overlap;
                        trackId = id;
                    }
                }

                if (trackId == -1) {
                    trackId = nextTrackId++;
                    tracks[trackId] = FaceTrack{};
                    tracks[trackId].id = trackId;
                }

                matchedTrackIds.push_back(trackId);

                FaceTrack& track = tracks[trackId];
                track.box = box;
                track.missedFrames = 0;

                // Compare with all registered face samples.
                double bestScore =
                    -std::numeric_limits<double>::infinity();

                for (const auto& person : people) {
                    double score = recognizer->match(
                        feature,
                        person.feature,
                        cv::FaceRecognizerSF::FR_COSINE
                    );

                    bestScore = std::max(bestScore, score);
                }

                bool recognized =
                    !people.empty() &&
                    bestScore >= MATCH_THRESHOLD;

                if (recognized) {
                    track.consecutiveMatches++;
                } else {
                    track.consecutiveMatches = 0;
                    track.confirmed = false;
                }

                if (track.consecutiveMatches >= REQUIRED_MATCHES)
                    track.confirmed = true;
       
                if (track.confirmed && !track.eventSent) {
                    auto now = EventClock::now();

                    if (now - lastHienEvent >= EVENT_COOLDOWN) {
                        // ===== CAPTURE RECOGNIZED FACE =====
                        fs::create_directories("captures");

                        // Lay vung mat, mo rong 30% de anh tu nhien hon
                        int padX = box.width * 30 / 100;
                        int padY = box.height * 30 / 100;

                        cv::Rect captureBox(
                            box.x - padX,
                            box.y - padY,
                            box.width + 2 * padX,
                            box.height + 2 * padY
                        );

                        // Dam bao khong vuot ra ngoai khung hinh
                        captureBox &= cv::Rect(0, 0, frame.cols, frame.rows);

                        std::string imagePath = "captures/Hien_latest.jpg";

                        cv::Mat capturedFace = frame(captureBox).clone();
                        cv::resize(capturedFace, capturedFace, cv::Size(240, 240));

                        bool imageSaved = cv::imwrite(
                            imagePath,
                            capturedFace,
                            {cv::IMWRITE_JPEG_QUALITY, 85}
                        );

                        if (imageSaved) {
                            std::cout << "[CAPTURE] Saved: "
                                    << imagePath << std::endl;
                        } else {
                            std::cerr << "[CAPTURE] Failed to save image\n";
                        }
                        std::cout
                            << "[EVENT] HIEN_DETECTED"
                            << " | Track ID: " << track.id
                            << " | Score: " << bestScore
                            << std::endl;

                        std::string payload =
                            "{\"face_event\":\"HIEN_DETECTED\","
                            "\"person\":\"Hien\","
                            "\"recognized\":true,"
                            "\"face_count\":" + std::to_string(faces.rows) + ","
                            "\"track_id\":" + std::to_string(track.id) + ","
                            "\"score\":" + std::to_string(bestScore) + "}";

                        int publishResult = mosquitto_publish(
                            mqttClient,
                            nullptr,
                            "v1/devices/me/telemetry",
                            static_cast<int>(payload.size()),
                            payload.c_str(),
                            1,
                            false
                        );

                        if (publishResult == MOSQ_ERR_SUCCESS) {
                            std::cout << "[MQTT] Publish queued\n";
                        } else {
                            std::cerr << "[MQTT] Publish failed: "
                                    << mosquitto_strerror(publishResult)
                                    << '\n';
                        }

                        lastHienEvent = now;
                    }

                    // Do not repeatedly emit for the same track,
                    // even when the global cooldown expires.
                    track.eventSent = true;
                }

                std::string name =
                    track.confirmed ? "Hien" : "Unknown";

                std::string label =
                    "#" + std::to_string(trackId) + " " + name;

                if (!people.empty()) {
                    label += " (" +
                        std::string(cv::format("%.3f", bestScore)) +
                        ")";
                }

                cv::Scalar color = track.confirmed
                    ? cv::Scalar(0, 255, 0)
                    : cv::Scalar(0, 0, 255);

                cv::rectangle(frame, box, color, 2);

                cv::putText(
                    frame, label,
                    cv::Point(box.x, std::max(25, box.y - 10)),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.55, color, 2
                );
            }

            // Remove tracks that have disappeared.
            for (auto it = tracks.begin(); it != tracks.end();) {
                if (std::find(matchedTrackIds.begin(),
                            matchedTrackIds.end(), it->first)
                    == matchedTrackIds.end()) {
                    it->second.missedFrames++;
                    it->second.consecutiveMatches = 0;
                    it->second.confirmed = false;
                }

                if (it->second.missedFrames > MAX_MISSED_FRAMES)
                    it = tracks.erase(it);
                else
                    ++it;
            }

            totalCameraMs += cameraMs;
            totalYuNetMs += yunetMs;
            totalSFaceMs += sfaceMs;
            measuredFrames++;
 
            if (measuredFrames >= 10) {
                std::cout << std::fixed
                        << std::setprecision(2)
                        << "\n--- Performance ---\n"
                        << "Camera: "
                        << totalCameraMs / measuredFrames
                        << " ms/frame\n"
                        << "YuNet: "
                        << totalYuNetMs / measuredFrames
                        << " ms/frame\n"
                        << "SFace: "
                        << totalSFaceMs / measuredFrames
                        << " ms/frame\n"
                        << "Frame age: "
                        << totalFrameAgeMs / measuredFrames
                        << " ms/frame\n"
                        << "Skipped frames: "
                        << reportSkipped << "\n"
                        << "-------------------" << std::endl;

                totalCameraMs = 0.0;
                totalYuNetMs = 0.0;
                totalSFaceMs = 0.0;
                totalFrameAgeMs = 0.0;
                reportSkipped = 0;
                measuredFrames = 0;
            }

            auto currentTime = std::chrono::steady_clock::now();

            double elapsed = std::chrono::duration<double>(
                currentTime - previousTime
            ).count();

            previousTime = currentTime;

            if (elapsed > 0.0) {
                frameTimes.push_back(elapsed);
            }

            if (frameTimes.size() > FPS_WINDOW) {
                frameTimes.pop_front();
            }

            double totalTime = std::accumulate(
                frameTimes.begin(),
                frameTimes.end(),
                0.0
            );

            double fps = totalTime > 0.0
                ? static_cast<double>(frameTimes.size()) / totalTime
                : 0.0;

            cv::putText(
                frame,
                "FPS: " + std::string(cv::format("%.1f", fps)),
                cv::Point(20, 35),
                cv::FONT_HERSHEY_SIMPLEX,
                0.8, cv::Scalar(0, 255, 255), 2
            );

            cv::putText(
                frame,
                "Faces: " + std::to_string(faces.rows),
                cv::Point(20, 70),
                cv::FONT_HERSHEY_SIMPLEX,
                0.8, cv::Scalar(0, 255, 255), 2
            );

            cv::imshow("Smart Home - Face Tracking", frame);

            int key = cv::waitKey(1) & 0xFF;

            if (key == 'q' || key == 27)
                break;

            if (enrolling && (key == 'e' || key == 'E')) {

                if (currentFeatures.size() != 1) {
                    std::cout
                        << "[ENROLL] Exactly one face required. Found: "
                        << currentFeatures.size()
                        << std::endl;
                    continue;
                }

                fs::create_directories(DATABASE);

                std::string path =
                    DATABASE + "/" + newName + ".yml";

                if (fs::exists(path)) {
                    std::cerr
                        << "[ENROLL] File already exists: "
                        << path
                        << "\nChoose another sample name.\n";
                    continue;
                }

                cv::FileStorage file(
                    path,
                    cv::FileStorage::WRITE
                );

                if (!file.isOpened()) {
                    std::cerr
                        << "[ENROLL] Cannot create file: "
                        << path << std::endl;
                    continue;
                }

                file << "feature" << currentFeatures[0];
                file.release();

                std::cout
                    << "[ENROLL] Saved: "
                    << path << std::endl;

                break;
            }
        }

        cv::destroyAllWindows();

    } catch (const cv::Exception& e) {
        std::cerr << "OpenCV error:\n"
                  << e.what() << '\n';
        exitCode = 1;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        exitCode = 1;
    }
    mosquitto_disconnect(mqttClient);
    mosquitto_loop_stop(mqttClient, false);
    mosquitto_destroy(mqttClient);
    mosquitto_lib_cleanup();

    return exitCode;
}
