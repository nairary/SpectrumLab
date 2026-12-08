#pragma once
#include <atomic>
#include <complex>
#include <vector>
#include "Core.h"



struct MonitorParameters
{
	double string_frequency = 0.0;
	double fcadr = 0.0;
	int horTotal = 0;
	int verTotal = 0;
};

class RealTimeViewer
{
public:
	RealTimeViewer(MonitorParameters& parameters) : m_monitor_parameters(parameters) {}
	void change_monitor_parameters(MonitorParameters& new_parameters);
	void processBlock(const std::complex<int16_t>* inputBlock, size_t count, const double fd);
	// Возвращает текстуру
	cv::Mat fast_image_restoration(std::vector<double>& signal, const double fd);
	cv::Mat get_last_image() const { return last_image; }
	double current_f_cadr() const { return m_monitor_parameters.string_frequency / m_monitor_parameters.verTotal; }
private:
	// Создаёт текстуру по данным из сигнала записи
	void synchronyze_images(std::vector<double>& interp_frame, int horTotal, int verTotal);
	MonitorParameters m_monitor_parameters = MonitorParameters{};
	std::atomic_bool m_first_frame = true;
	std::vector<float> m_etalon_cadr{};
	std::vector<float> m_etalon_string{};
	cv::Mat last_image;

};
