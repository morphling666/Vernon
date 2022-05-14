#include "prt.h"
#include "iostream"
using namespace std;
using namespace Eigen;

PrecomputedRadianceTransfer::PrecomputedRadianceTransfer() {}

PrecomputedRadianceTransfer::PrecomputedRadianceTransfer(int &width, int &height, int order) {
    cubemapDirs.reserve(6 * width * height);
    for (int i = 0; i < 6; i++)
    {
        Eigen::Vector3f faceDirX = cubemapFaceDirections[i][0];
        Eigen::Vector3f faceDirY = cubemapFaceDirections[i][1];
        Eigen::Vector3f faceDirZ = cubemapFaceDirections[i][2];
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                float u = 2 * ((x + 0.5) / width) - 1;
                float v = 2 * ((y + 0.5) / height) - 1;
                Eigen::Vector3f dir = (faceDirX * u + faceDirY * v + faceDirZ).normalized();
                int index = i * width * height + y * height + x;
                cubemapDirs[index] = dir;
            }
        }
    }
    SHOrder = order;
}

vector<Vector3f> PrecomputedRadianceTransfer::PrecomputeCubemapSHStage1(const int &width, const int &height,
                                                      vector<Vector3f> &pixels) {
    vector<Vector3f> light_coeff(SHOrder * SHOrder, Vector3f::Zero());
    int coeff_index = 0;
    for(int l = 0; l < SHOrder; ++l) {
        for(int m = -l; m <= l; ++m){
            //cout<<"co="<<coeff_index<<endl;
            for (int i = 0; i < 6; i++)
            {
                for (int y = 0; y < height; y++)
                {
                    for (int x = 0; x < width; x++)
                    {
                        float u = 2 * ((x + 0.5) / width) - 1;
                        float v = 2 * ((y + 0.5) / height) - 1;
                        int index = i * width * height + y * height + x;
                        Vector3d dir(cubemapDirs[index].x(), cubemapDirs[index].y(), cubemapDirs[index].z());
                        float coeff = sh.EvalSH(l, m, dir) * CalcArea(u, v, width, height);
                        light_coeff[coeff_index] += coeff * pixels[index];
                    }
                }
            }
            coeff_index++;
        }
    }
    return light_coeff;
}

vector<vector<float>> PrecomputedRadianceTransfer::PrecomputeCubemapSHStage2(const int &width, const int &height,
                                                                        vector<Vector3f> &normals) {
    vector<vector<float>> transport_coeff(normals.size());
    for(size_t k = 0; k < normals.size(); ++k) {
        vector<float> coeff(SHOrder * SHOrder, 0.0f);
        int coeff_index = 0;
        for(int l = 0; l < SHOrder; ++l) {
            for(int m = -l; m <= l; ++m){
                for (int i = 0; i < 6; i++)
                {
                    for (int y = 0; y < height; y++)
                    {
                        for (int x = 0; x < width; x++)
                        {
                            float u = 2 * ((x + 0.5) / width) - 1;
                            float v = 2 * ((y + 0.5) / height) - 1;
                            int index = i * width * height + y * height + x;
                            Vector3d dir(cubemapDirs[index].x(), cubemapDirs[index].y(), cubemapDirs[index].z());
                            float diffuse = max(0.0f, cubemapDirs[index].dot(normals[k]));
                            coeff[coeff_index] += sh.EvalSH(l, m, dir) *
                                                            CalcArea(u, v, width, height) * diffuse;
                        }
                    }
                }
                coeff_index++;
            }
        }
        transport_coeff[k] = coeff;
    }
    return transport_coeff;
}
