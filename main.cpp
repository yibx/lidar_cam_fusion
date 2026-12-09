#include <cstdio>
#include <cstdlib>
#include <string>

#include "app/app_config.h"
#include "app/application.h"
#include "common/infrastructure/log.h"
#include "common/infrastructure/signal_handler.h"

int main(int argc, char **argv) {
    lcf::app::CommandLineOptions options;
    std::string error;
    if (!lcf::app::CommandLineOptions::parse(argc, argv, &options, &error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        lcf::app::CommandLineOptions::print_usage();
        return EXIT_FAILURE;
    }
    if (options.show_help) {
        lcf::app::CommandLineOptions::print_usage();
        return EXIT_SUCCESS;
    }

    lcf::app::AppConfig config;
    if (!config.load(options.config_path, &error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return EXIT_FAILURE;
    }
    options.apply(&config);

    lcf::common::Logger::init(config.log_file, config.enable_log_file, config.log_level);
    lcf::common::SignalHandler::install();

    lcf::app::Application application(config);
    const int status = application.run();
    lcf::common::Logger::shutdown();
    return status;
}
