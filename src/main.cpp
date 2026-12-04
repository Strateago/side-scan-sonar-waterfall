#include <iostream>
#include <fstream>
#include <vector>
#include <math.h>
#include <opencv2/opencv.hpp>

using namespace std;
typedef unsigned int U32; // int -> 4 bytes = 32 bits
typedef float F32; // float -> 4 bytes = 32 bits

struct SYS5000HEADER{
    U32 numberBytes; // total number of bytes in page
    U32 pageVersion;
    U32 configuration;
    U32 pingNumber;
    U32 numSamples;
    // count of samples in processed side-scan data,
    // ifprocessed data exists in page, or count
    // of samples in rawdata channels ifno
    // processed data exists. The difference is
    // stored in numSamplesExtra (type3 hdr).
    U32 beamsToDisplay;
    U32 errorFlags;
    U32 range;
    U32 speedFish;
    U32 speedSound;
    U32 resMode;
    U32 txWaveform;
    U32 respDiv;
    U32 respFreq;
    U32 manualSpeedSwitch;
    U32 despeckleSwitch;
    U32 speedFilterSwitch;
    U32 year;
    U32 month;
    U32 day;
    U32 hour;
    U32 minute;
    U32 second;
    U32 hSecond;
    U32 fixTimeHour;
    U32 fixTimeMinute;
    float fixTimeSecond;
    float heading; // heading from towfish compass
    float pitch; // pitch from compass
    float roll; // roll from compass
    float depth; // from towfish
    float altitude; // from towfish
    float temperature; // from towfish
    float speed; // from GPS, updated on GPS update,m/s
    float shipHeading; // from GPS { Course Over Ground
    float magneticVariation; // from GPS
    double shipLat; // GPS, radians
    double shipLon; // GPS, radians
    double fishLat; // rads
    double fishLon; // rads
    // Added at version 3
    U32 tvgPage;
    U32 headerSize; // number of bytes in header
    U32 fixTimeYear;
    U32 fixTimeMonth;
    U32 fixTimeDay;
    float auxPitch; // aux data from AUV or other sensors
    float auxRoll;
    float auxDepth;
    float auxAlt;
    float cableOut;
    float fseconds; // fractional seconds
    U32 altimeter; // altimeter off|on
    U32 sampleFreq;
    U32 depressorType;
    U32 cableType;
    F32 shieveXoff;
    F32 shieveYoff;
    F32 shieveZoff;
    F32 GPSheight;
    U32 rawDataConfig; // upper word = stbd config, lower = port
};

struct PING{
    SYS5000HEADER header;
    unsigned short data_size;
    unsigned short *channels[10];
};

PING load_ping(ifstream &file){
    PING ping;
    U32 marker;
    streampos init;

    file.read((char*)&marker, sizeof(U32));
    assert(marker == 0xFFFFFFFF);

    init = file.tellg();

    file.read((char*)&ping.header, sizeof(SYS5000HEADER));
    assert(ping.header.pageVersion == 5000); // Must be 5000

    file.read((char*)&ping.data_size, sizeof(unsigned short));

    for(int i = 0; i < 10; i++){
        ping.channels[i] = new unsigned short[ping.data_size];
        file.read((char*)ping.channels[i], ping.data_size * sizeof(unsigned short));
    }

    file.seekg(init + static_cast<streamoff>(ping.header.numberBytes));

    return ping;
}

int main(int argc, char *argv[]){
    if(argc < 2){
        printf("Usage: %s <path_to_file_sdf>\n", argv[0]);
        exit(1);
    }

    ifstream file;
    vector<PING> ping;
    double dx = 10;
    double dy = 3.3;

    printf("file = %s\n", argv[1]);
    file.open(argv[1], ios::binary | ios::in);
    if(!file.is_open()){
        printf("Error: could not open file %s\n", argv[1]);
        exit(1);
    }

    while(file.peek() != EOF){
        ping.push_back(load_ping(file));
    }

    printf("Done reading file %s\n", argv[1]);
    file.close();

    vector<vector<int>> beams;
    vector<int> ping_beams;
    int n_beams = 0;

    for(size_t i = 0; i < ping.size(); i++) {
        for(int j = 4; j >= 0; j--){
            if(ping[i].header.beamsToDisplay & (1 << j)) {
                ping_beams.push_back(j);
                n_beams++;
            }
        }
        beams.push_back(ping_beams);
        ping_beams.clear();
    }
    
    U32 half = ping[0].data_size;

    // Base image and detecting the first real measure foreach beam (k1 and k2)
    cv::Mat waterfall_base(2 * half, n_beams, CV_16U, cv::Scalar(0));
    vector<U32> k1_list, k2_list;
    int col_base = 0;

    for(size_t i = 0; i < ping.size(); i++) {
        for(auto it = beams[i].begin(); it != beams[i].end(); it++) {
            bool found1 = false, found2 = false;
            U32 k1 = 0, k2 = 0;
            for(U32 k = 0; k < half; k++) {
                unsigned short *value1 = ping[i].channels[*it];
                waterfall_base.at<unsigned short>(half - 1 - k, col_base) = value1[k];

                unsigned short *value2 = ping[i].channels[*it + 5];
                waterfall_base.at<unsigned short>(half + k, col_base) = value2[k];

                if(!found1) {
                    if(k > 50 && k < half - 1 && (value1[k-1] + value1[k] + value1[k+1])/3 > 30) found1 = true;
                    else k1++;
                }
                if(!found2) {
                    if(k > 50 && k < half - 1 &&(value2[k-1] + value2[k] + value2[k+1])/3 > 30) found2 = true;
                    else k2++;
                }

                // cout << "Ping " << i << ", Beam " << *it << ", k = " << k << ", value1 = " << value1 << ", value2 = " << value2 << endl;
            }
            k1_list.push_back(k1);
            k2_list.push_back(k2);
            col_base++;
            // return 0;
        }
    }

    // Projection
    cv::Mat waterfall_proj(2 * half, n_beams, CV_16U, cv::Scalar(0));

    for(int col = 0; col < n_beams; col++) {
        U32 k1 = k1_list[col];
        U32 k2 = k2_list[col];

        for(U32 new_k = 0; new_k < half; new_k++) {
            U32 hip_k1 = (U32)lround(hypot((double)new_k, (double)k1));
            if(hip_k1 < half) {
                waterfall_proj.at<unsigned short>(half - 1 - new_k, col) = waterfall_base.at<unsigned short>(half - 1 - hip_k1, col);
            }

            U32 hip_k2 = (U32)lround(hypot((double)new_k, (double)k2));
            if(hip_k2 < half) {
                waterfall_proj.at<unsigned short>(half + new_k, col) = waterfall_base.at<unsigned short>(half + hip_k2, col);
            }
        }
    }

    // E2 - Base image
    for(int i = 0; i < waterfall_base.rows; i++) {
        double sum = 0.0;
        for(int col = 0; col < waterfall_base.cols; col++) {
            sum += waterfall_base.at<unsigned short>(i, col);
        }
        double m_i = sum / waterfall_base.cols;

        if(m_i > 10.0) {
            for(int col = 0; col < waterfall_base.cols; col++) {
                waterfall_base.at<unsigned short>(i, col) = 80.0 * waterfall_base.at<unsigned short>(i, col) / m_i;
            }
        }
    }

    // E1 - Resize and save the base image
    double ratio = dx / dy;
    cv::Mat waterfall_base_resized;
    cv::resize(waterfall_base, waterfall_base_resized, cv::Size(), ratio, 1.0);
    cv::imwrite("./output.jpeg", waterfall_base_resized);

    // E2 - Projected image
    for(int i = 0; i < waterfall_proj.rows; i++) {
        double sum = 0.0;
        for(int col = 0; col < waterfall_proj.cols; col++) {
            sum += waterfall_proj.at<unsigned short>(i, col);
        }
        double m_i = sum / waterfall_proj.cols;

        if(m_i > 10.0) {
            for(int col = 0; col < waterfall_proj.cols; col++) {
                waterfall_proj.at<unsigned short>(i, col) = 80.0 * waterfall_proj.at<unsigned short>(i, col) / m_i;
            }
        }
    }

    // Resize projection and save the image
    cv::Mat waterfall_proj_resized;
    cv::resize(waterfall_proj, waterfall_proj_resized, cv::Size(), ratio, 1.0);
    cv::imwrite("./output_proj.jpeg", waterfall_proj_resized);

    // Free memory
    for(int i = 0; i < ping.size(); i++){
        for(int j = 0; j < 10; j++){
            delete[] ping[i].channels[j];
        }
    }

    return 0;
}