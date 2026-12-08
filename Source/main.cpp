#include "Application.h"

#include <exception>
#include <iostream>

int main()
{
    try
    {
        Application application;
        application.Run();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "SpectrumLab: " << error.what() << '\n';
        return 1;
    }
}
