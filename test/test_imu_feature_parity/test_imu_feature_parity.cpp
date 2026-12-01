#include <unity.h>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "imu_feature_extractor.h"
#include "../../src/services/imu_feature_extractor.cpp"

namespace {

struct GoldenCase {
    std::string name;
    std::vector<ImuSample> samples;
    std::vector<double> expectedFeatures;
};

struct GoldenFixture {
    double tolerance = 1e-4;
    std::vector<GoldenCase> cases;
};

void skipWhitespace(const std::string& text, size_t& pos) {
    while (pos < text.size() &&
           (text[pos] == ' ' || text[pos] == '\t' || text[pos] == '\r' || text[pos] == '\n')) {
        ++pos;
    }
}

std::string parseJsonString(const std::string& text, size_t& pos) {
    skipWhitespace(text, pos);
    TEST_ASSERT_TRUE_MESSAGE(pos < text.size() && text[pos] == '"', "Expected JSON string");
    ++pos;
    std::string result;
    while (pos < text.size() && text[pos] != '"') {
        if (text[pos] == '\\' && pos + 1 < text.size()) {
            ++pos;
        }
        result.push_back(text[pos++]);
    }
    TEST_ASSERT_TRUE_MESSAGE(pos < text.size() && text[pos] == '"', "Unterminated JSON string");
    ++pos;
    return result;
}

double parseJsonNumber(const std::string& text, size_t& pos) {
    skipWhitespace(text, pos);
    const char* start = text.c_str() + pos;
    char* end = nullptr;
    double value = std::strtod(start, &end);
    TEST_ASSERT_TRUE_MESSAGE(end != start, "Expected JSON number");
    pos = static_cast<size_t>(end - text.c_str());
    return value;
}

std::vector<double> parseNumberArray(const std::string& text, size_t& pos) {
    skipWhitespace(text, pos);
    TEST_ASSERT_TRUE_MESSAGE(pos < text.size() && text[pos] == '[', "Expected '['");
    ++pos;
    std::vector<double> values;
    skipWhitespace(text, pos);
    while (pos < text.size() && text[pos] != ']') {
        values.push_back(parseJsonNumber(text, pos));
        skipWhitespace(text, pos);
        if (pos < text.size() && text[pos] == ',') {
            ++pos;
            skipWhitespace(text, pos);
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(pos < text.size() && text[pos] == ']', "Expected ']'");
    ++pos;
    return values;
}

std::vector<ImuSample> parseSamplesArray(const std::string& text, size_t& pos) {
    skipWhitespace(text, pos);
    TEST_ASSERT_TRUE_MESSAGE(pos < text.size() && text[pos] == '[', "Expected '[' for samples");
    ++pos;
    std::vector<ImuSample> samples;
    skipWhitespace(text, pos);
    while (pos < text.size() && text[pos] != ']') {
        std::vector<double> row = parseNumberArray(text, pos);
        TEST_ASSERT_EQUAL_UINT32(6, row.size());
        ImuSample sample;
        sample.ax = static_cast<float>(row[0]);
        sample.ay = static_cast<float>(row[1]);
        sample.az = static_cast<float>(row[2]);
        sample.gx = static_cast<float>(row[3]);
        sample.gy = static_cast<float>(row[4]);
        sample.gz = static_cast<float>(row[5]);
        samples.push_back(sample);
        skipWhitespace(text, pos);
        if (pos < text.size() && text[pos] == ',') {
            ++pos;
            skipWhitespace(text, pos);
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(pos < text.size() && text[pos] == ']', "Expected ']' for samples");
    ++pos;
    return samples;
}

GoldenFixture loadGoldenFixture() {
    const std::vector<std::string> candidatePaths = {
        "test/test_imu_feature_parity/imu_features_golden_vectors.json",
        "imu_features_golden_vectors.json",
    };

    std::string content;
    for (const auto& path : candidatePaths) {
        std::ifstream file(path);
        if (file.is_open()) {
            std::ostringstream buffer;
            buffer << file.rdbuf();
            content = buffer.str();
            break;
        }
    }
    TEST_ASSERT_FALSE_MESSAGE(content.empty(), "Could not open imu_features_golden_vectors.json");

    GoldenFixture fixture;

    // Extract tolerance
    size_t tolPos = content.find("\"tolerance\"");
    TEST_ASSERT_TRUE_MESSAGE(tolPos != std::string::npos, "Missing tolerance field");
    tolPos = content.find(':', tolPos) + 1;
    fixture.tolerance = parseJsonNumber(content, tolPos);

    // Extract cases array
    size_t casesPos = content.find("\"cases\"");
    TEST_ASSERT_TRUE_MESSAGE(casesPos != std::string::npos, "Missing cases field");
    casesPos = content.find('[', casesPos);
    TEST_ASSERT_TRUE_MESSAGE(casesPos != std::string::npos, "Missing cases '['");

    size_t searchPos = casesPos;
    while (true) {
        size_t namePos = content.find("\"name\"", searchPos);
        if (namePos == std::string::npos) {
            break;
        }
        GoldenCase gc;
        size_t valPos = content.find(':', namePos) + 1;
        gc.name = parseJsonString(content, valPos);

        size_t samplesPos = content.find("\"samples\"", valPos);
        TEST_ASSERT_TRUE_MESSAGE(samplesPos != std::string::npos, "Missing samples field");
        size_t samplesValPos = content.find(':', samplesPos) + 1;
        gc.samples = parseSamplesArray(content, samplesValPos);

        size_t expectedPos = content.find("\"expected_features\"", samplesValPos);
        TEST_ASSERT_TRUE_MESSAGE(expectedPos != std::string::npos, "Missing expected_features field");
        size_t expectedValPos = content.find(':', expectedPos) + 1;
        gc.expectedFeatures = parseNumberArray(content, expectedValPos);

        fixture.cases.push_back(gc);
        searchPos = expectedValPos;
    }

    TEST_ASSERT_TRUE_MESSAGE(fixture.cases.size() >= 3, "Expected at least 3 golden cases");
    return fixture;
}

void assertCaseMatchesWithOffset(const GoldenCase& gc, double tolerance, uint16_t writeIndex) {
    TEST_ASSERT_EQUAL_UINT32(MODEL_WINDOW_SAMPLES, gc.samples.size());
    TEST_ASSERT_EQUAL_UINT32(MODEL_FEATURE_COUNT, gc.expectedFeatures.size());

    // Place chronological samples starting at writeIndex to exercise ring-buffer wrap-around
    ImuSample ringBuffer[MODEL_WINDOW_SAMPLES];
    for (uint16_t i = 0; i < MODEL_WINDOW_SAMPLES; ++i) {
        uint16_t ringIdx = (writeIndex + i) % MODEL_WINDOW_SAMPLES;
        ringBuffer[ringIdx] = gc.samples[i];
    }

    double actual[MODEL_FEATURE_COUNT];
    ImuFeatureExtractor::computeFeatures(ringBuffer, writeIndex, MODEL_WINDOW_SAMPLES, actual);

    for (int f = 0; f < MODEL_FEATURE_COUNT; ++f) {
        const double diff = std::fabs(actual[f] - gc.expectedFeatures[f]);
        std::ostringstream msg;
        msg << gc.name << " (writeIndex=" << writeIndex << ") feature[" << f << "]"
            << " actual=" << actual[f] << " expected=" << gc.expectedFeatures[f]
            << " diff=" << diff << " > " << tolerance;
        TEST_ASSERT_TRUE_MESSAGE(diff <= tolerance, msg.str().c_str());
    }
}

}  // namespace

void setUp(void) {}
void tearDown(void) {}

void test_imu_features_parity_linear_buffer(void) {
    GoldenFixture fixture = loadGoldenFixture();
    for (const auto& gc : fixture.cases) {
        assertCaseMatchesWithOffset(gc, fixture.tolerance, 0);
    }
}

void test_imu_features_parity_wrapped_ring_buffer(void) {
    GoldenFixture fixture = loadGoldenFixture();
    for (const auto& gc : fixture.cases) {
        assertCaseMatchesWithOffset(gc, fixture.tolerance, 23);
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_imu_features_parity_linear_buffer);
    RUN_TEST(test_imu_features_parity_wrapped_ring_buffer);
    return UNITY_END();
}
