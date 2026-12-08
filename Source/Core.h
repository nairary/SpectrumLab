#pragma once

#include "imgui/imgui.h"
#include <algorithm>
#include <cstddef>
#include <vector>
#include <cmath>
#include <numeric>


#include <gsl/gsl_interp.h>
#include <opencv2/core.hpp>

template<typename T>
struct CrossCorrelation
{
    std::vector<T> corr_coeff;
    std::vector<T> lags;
    void clear()
    {
        corr_coeff.clear();
        lags.clear();
    }
};

// Шаблон функции для изменения значения колесиком мыши
template<typename T>
void changeWithMouseWheel(T& value, double accuracy = 1)
{
	if (!ImGui::IsItemHovered())
		return;
	ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);
	if (ImGui::IsItemHovered())
	{
		T wheel = static_cast<T>(ImGui::GetIO().MouseWheel);
		if (wheel)
		{
			if (ImGui::IsItemActive())
			{
				ImGui::SetKeyboardFocusHere(-1);
			}
			else
			{
				value += wheel / accuracy;
			}
		}
	}
}

template<typename T>
void VectorPadding(std::vector<T>& input, size_t L)
{
    if (input.size() < L)
        input.resize(L);
    return;
}

template<typename T>
std::vector<T> circshift(const std::vector<T>& in, int xdim, int ydim, int xshift, int yshift)
{
    std::vector<T> out(in.size());
    for (int i = 0; i < xdim; i++) {
        int ii = (i + xshift) % xdim;
        if (ii < 0) ii = xdim + ii;
        for (int j = 0; j < ydim; j++) {
            int jj = (j + yshift) % ydim;
            if (jj < 0) jj = ydim + jj;
            out[ii * ydim + jj] = in[i * ydim + j];
        }
    }
    return out;
}

// Переменная n - длина корреляции
template<typename T>
float find_coefficient(const std::vector<T>& X, const std::vector<T>& Y, int n) {
    T sum_X = 0, sum_Y = 0, sum_XY = 0;
    T squareSum_X = 0, squareSum_Y = 0;
    for (int i = 0; i < n; i++) {
        sum_X = sum_X + X[i];
        sum_Y = sum_Y + Y[i];
        sum_XY = sum_XY + X[i] * Y[i];
        squareSum_X = squareSum_X + X[i] * X[i];
        squareSum_Y = squareSum_Y + Y[i] * Y[i];
    }
    float corr = (float)(n * sum_XY - sum_X * sum_Y) / sqrt((n * squareSum_X - sum_X * sum_X) * (n * squareSum_Y - sum_Y * sum_Y));
    return corr;
}

template<typename T>
CrossCorrelation<T> shiftCorrelation(const std::vector<T>& X, const std::vector<T>& Y, int n)
{
    CrossCorrelation<T> corr_function;
    corr_function.corr_coeff.resize(n);
    corr_function.lags.resize(n);
    std::vector<T> tmp(n);
    for (int i = 0; i < n; i++)
        tmp[i] = X[i];
    int shift = 0;
    for (int i = 0; i < n; i++)
    {
        // Каждый раз сдвигаем на 1 отсчёт, не на n
        tmp = circshift(tmp, n, 1, shift, 0);

        //tmp = vector_shift(tmp, shift);
        corr_function.corr_coeff[i] = find_coefficient(tmp, Y, n);
        corr_function.lags[i] = i;
        shift = 1;
    }
    return corr_function;
}



template<typename T>
std::vector<T> diffSig(std::vector<T>& sig)
{
    const size_t N = sig.size();
    std::vector<T> result(N);
    for (size_t i = 0; i + 1 < N; i++) {
        result[i] = sig[i + 1] - sig[i];
    }
    return result;
}

template<typename T>
std::vector<T> elem_dif(std::vector<T>& vec1, std::vector<T>& vec2)
{
    if (vec1.size() != vec2.size())
        return std::vector<T>();
    std::vector<T> result(vec1.size());
    for (size_t i = 0; i < vec1.size(); i++)
    {
        result[i] = vec1[i] - vec2[i];
    }
    return result;
}

template<typename T>
double var(std::vector<T>& data)
{
    if (data.size() <= 1)
        return 0.0;

    double sum = std::accumulate(data.begin(), data.end(), 0.0);
    double mean = sum / data.size();

    double sumSquareDiff = 0.0;
    for (auto& value : data)
    {
        sumSquareDiff += std::pow(value - mean, 2);
    }
    return sumSquareDiff / (data.size() - 1);
}

std::vector<double> interp(std::vector<double>& x, std::vector<double>& y, std::vector<double>& x_new);
std::vector<double> interp_double(std::vector<double>& y, double sample_rate_old, double sample_rate_new, int L = 0);
void RTSynchronize(std::vector<double>& imageData, const std::vector<float>& etalon_string, const std::vector<float>& etalon_cadr, const int horTotal, const int verTotal);
std::vector <float> PlaneOnHor(std::vector<double>& sig, int verT, int horT);
std::vector<float> FindDHor(std::vector<float> vec1, std::vector<float> vec2);
std::vector <float> PlaneOnVer(std::vector<double>& sig, int verT, int horT);
void imadjust(const std::vector<char>& src, cv::Mat1b& dst, int horTotal, int verTotal, int tol = 1, cv::Vec2i in = cv::Vec2i(0,255), cv::Vec2i out = cv::Vec2i(0, 255));
