#include "RealTimeViewer.h"
#include <opencv2/imgproc.hpp>
#include <stdexcept>

void RealTimeViewer::change_monitor_parameters(MonitorParameters& new_parameters)
{
	m_monitor_parameters = new_parameters;
	std::vector<float>{}.swap(m_etalon_cadr);
	std::vector<float>{}.swap(m_etalon_string);
	m_etalon_cadr.resize(m_monitor_parameters.verTotal);
	m_etalon_string.resize(m_monitor_parameters.horTotal);
}

void RealTimeViewer::processBlock(const std::complex<int16_t>* inputBlock, size_t count, const double fd)
{

	int samples_per_cadr = static_cast<int>(std::ceil(fd / m_monitor_parameters.fcadr));
	if (count < samples_per_cadr || inputBlock == nullptr) return;
	std::vector<double> signal(samples_per_cadr);
	for (int i = 0; i < samples_per_cadr; ++i)
	{
		auto real = inputBlock[i].real();
		auto imag = inputBlock[i].imag();
		signal[i] = std::sqrt(double(real) * real + double(imag) * imag);
	}
	last_image = fast_image_restoration(signal, fd);
}

cv::Mat RealTimeViewer::fast_image_restoration(std::vector<double>& signal, const double fd)
{

	const int horTotal = m_monitor_parameters.horTotal;
	const int verTotal = m_monitor_parameters.verTotal;
	const size_t L = horTotal * verTotal;
	const double f_pix = L * m_monitor_parameters.fcadr;
	std::vector<char> image(L);
	if (m_monitor_parameters.fcadr < 20.0)
	{
		throw std::runtime_error("Signal size is less then needed!\n");
	}

	int samples_per_cadr = static_cast<int>(std::ceil(fd / m_monitor_parameters.fcadr));

	// Ненужное копирование. Нужно переделать через std::ranges::view
	std::vector<double> frame(samples_per_cadr);
	for (size_t i = 0; i < samples_per_cadr; i++)
	{
		frame[i] = signal[i];
	}
	auto interp_frame = interp_double(frame, fd, f_pix);
	VectorPadding(interp_frame, L);

	// Синхронизация. Возможно, стоит её сделать опциональной
	if (m_first_frame.load())
	{
		synchronyze_images(interp_frame, horTotal, verTotal);
	}
	else
	{
		RTSynchronize(interp_frame, m_etalon_string, m_etalon_cadr, horTotal, verTotal);
	}
	auto max_element = std::max_element(interp_frame.begin(), interp_frame.end());
	if (*max_element <= 0) return cv::Mat::zeros(verTotal, horTotal, CV_8UC3);
	for (size_t j = 0; j < L; j++)
	{
		image[j] = static_cast<char>(interp_frame[j] / (*max_element) * 255);
	}

	cv::Mat1b dst_every(verTotal, horTotal, CV_8UC1);
	imadjust(image, dst_every, horTotal, verTotal, 1);
	cv::Mat rgb_image;
	cv::cvtColor(dst_every, rgb_image, cv::COLOR_GRAY2RGB);
	return rgb_image;
}

void RealTimeViewer::synchronyze_images(std::vector<double>& interp_frame, int horTotal, int verTotal)
{
	std::vector<float>{}.swap(m_etalon_cadr);
	std::vector<float>{}.swap(m_etalon_string);
	m_etalon_cadr.resize(verTotal);
	m_etalon_string.resize(horTotal);
	for (size_t j = 0; j < horTotal; j++)
	{
		for (size_t i = 0; i < verTotal; i++)
		{
			m_etalon_cadr[i] += (float)interp_frame[i * horTotal + j];
			m_etalon_string[j] += (float)interp_frame[i * horTotal + j];
		}
	}
	auto diff_hor = diffSig(m_etalon_cadr);
	auto diff_ver = diffSig(m_etalon_string);

	auto ind_hor = std::distance(diff_hor.begin(), std::max_element(diff_hor.begin(), diff_hor.end()));
	auto ind_ver = std::distance(diff_ver.begin(), std::max_element(diff_ver.begin(), diff_ver.end()));

	m_etalon_cadr = circshift(m_etalon_cadr, m_etalon_cadr.size(), 1, -(ind_hor), 0);
	m_etalon_string = circshift(m_etalon_string, m_etalon_string.size(), 1, -(ind_ver), 0);


	m_first_frame.store(false);
}
