#include <zephyr/devicetree.h>

#define ROBOT_HAS_CAN (IS_ENABLED(CONFIG_ROBOT_CAN) && \
                       DT_NODE_HAS_STATUS(DT_CHOSEN(zephyr_canbus), okay))
#define ROBOT_HAS_UART (IS_ENABLED(CONFIG_ROBOT_UART) && \
                        DT_NODE_HAS_STATUS(DT_ALIAS(robot_uart), okay))

#if defined(CONFIG_ROBOT_CAN) && !ROBOT_HAS_CAN
#error "CONFIG_ROBOT_CAN requires an enabled zephyr,canbus Devicetree chosen node"
#endif
#if defined(CONFIG_ROBOT_UART) && !ROBOT_HAS_UART
#error "CONFIG_ROBOT_UART requires an enabled robot-uart Devicetree alias"
#endif

#if ROBOT_HAS_CAN || ROBOT_HAS_UART
#include "communication/endpoint_setup.hpp"
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#endif

#if ROBOT_HAS_UART && defined(CONFIG_ROBOT_UART_DMA)
#include "drivers/uart/zephyr_uart_dt.hpp"
#include <zephyr/linker/section_tags.h>
#endif

#if defined(CONFIG_ROBOT_M3508)
#include "device/motor/dji/c620_current_group.hpp"
#include "device/motor/dji/m3508/m3508.hpp"
#include "device/motor/dji/protocol/c620.hpp"
static_assert(DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate) == 1000000,
              "C620 requires a 1 Mbit/s CAN bus");
#endif

#if defined(CONFIG_ROBOT_REFEREE)
#include "device/referee/referee.hpp"
static_assert(DT_PROP(DT_ALIAS(robot_uart), current_speed) == 115200,
              "The referee regular link requires a 115200 baud UART");
#endif

#if ROBOT_HAS_CAN || ROBOT_HAS_UART
LOG_MODULE_REGISTER(robot);

using namespace robot::communication;

namespace {

#if ROBOT_HAS_CAN
constinit robot::drivers::ZephyrCan can_driver{
    DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus)), robot::drivers::CanBackend::bxcan_irq};
TxStorage<CanFrame> can_tx;
CanEndpointStorage can_storage{can_driver, can_tx, CanBus::can1};
CanEndpoint can{can_storage};
#if defined(CONFIG_ROBOT_M3508)
using namespace robot::device::motor::dji;
constexpr unsigned m3508_id = CONFIG_ROBOT_M3508_ID;
CAN_RX_REGISTER(can1, m3508_feedback, feedback_id(m3508_id), 0x7ff, false);
M3508 m3508{{m3508_id}};
C620CurrentGroup c620_group{can, m3508_id <= 4 ? C620Group::ids_1_to_4 : C620Group::ids_5_to_8};
#endif
#endif

#if ROBOT_HAS_UART
#ifdef CONFIG_ROBOT_UART_DMA
__nocache constinit robot::drivers::UartDmaBuffers uart_dma{};
constexpr auto uart_dma_resources = ROBOT_UART_DMA_RESOURCES(DT_ALIAS(robot_uart), uart_dma);
static_assert(uart_dma_resources.tx_controller && uart_dma_resources.rx_controller,
              "CONFIG_ROBOT_UART_DMA requires enabled tx and rx DMA channels on robot-uart");
constexpr auto uart_backend = UartBackend::async_dma;
#else
constexpr robot::drivers::UartDmaResources uart_dma_resources{};
constexpr auto uart_backend = UartBackend::interrupt;
#endif
constinit robot::drivers::ZephyrUart uart_driver{
    DEVICE_DT_GET(DT_ALIAS(robot_uart)), robot::drivers::UartPlatform::stm32, uart_dma_resources};
UartChunk uart_rx[CONFIG_ROBOT_UART_RX_QUEUE_DEPTH];
TxStorage<UartPayload> uart_tx;
UartEndpointStorage uart_storage{uart_driver, uart_tx, uart_rx};
UartEndpoint uart{uart_storage};
#if defined(CONFIG_ROBOT_REFEREE)
robot::device::referee::Referee referee;
#endif
#endif

} // namespace
#endif

int main()
{
#if ROBOT_HAS_CAN
    const int can_status = can.start();
    if (can_status != 0) {
        LOG_ERR("CAN startup failed: %d", can_status);
    }
#endif
#if ROBOT_HAS_UART
    const int uart_status = uart.start(UartConfig{uart_backend});
    if (uart_status != 0) {
        LOG_ERR("UART startup failed: %d", uart_status);
    }
#endif

#if ROBOT_HAS_CAN || ROBOT_HAS_UART
    static const ServiceEndpoint endpoints[]{
#if ROBOT_HAS_CAN
        can,
#endif
#if ROBOT_HAS_UART
        uart,
#endif
    };
    const int service_status = start_service(endpoints);
    if (service_status != 0) {
        LOG_ERR("Transport service startup failed: %d", service_status);
        return service_status;
    }
    for (;;) {
        TxCompletion completion{};
#if ROBOT_HAS_CAN
        if (can.state() == EndpointState::recovering) {
#if defined(CONFIG_ROBOT_M3508)
            m3508.set_link(false);
            c620_group.clear_requests();
#endif
            const int status = can.recover();
            if (status != 0 && status != -EAGAIN) {
                LOG_ERR("CAN recovery failed: %d", status);
            }
        }
        while (can.try_take_completion(completion)) {
#if defined(CONFIG_ROBOT_M3508)
            c620_group.accept_completion(completion);
#endif
            if (completion.outcome == TxOutcome::failed) {
                LOG_WRN("CAN TX failed: %d", completion.backend_status);
            }
        }
#if defined(CONFIG_ROBOT_M3508)
        const bool can_up = can.state() == EndpointState::running;
        m3508.set_link(can_up);
        CanFrame frame{};
        if (can_up && can.read_latest(m3508_feedback, frame)) {
            m3508.receive(frame);
        } else if (!can_up) {
            c620_group.clear_requests();
        }
        static auto motor_state = robot::device::Availability::link_down;
        const auto motor = m3508.latest(monotonic_us());
        if (motor.state != motor_state) {
            motor_state = motor.state;
            LOG_INF("M3508 %u state: %d", m3508_id, static_cast<int>(motor_state));
        }
#endif
#endif
#if ROBOT_HAS_UART
        if (uart.state() == EndpointState::recovering) {
#if defined(CONFIG_ROBOT_REFEREE)
            referee.set_link(false);
#endif
            const int status = uart.recover();
            if (status != 0 && status != -EAGAIN) {
                LOG_ERR("UART recovery failed: %d", status);
            }
        }
        while (uart.try_take_completion(completion)) {
            if (completion.outcome == TxOutcome::failed || completion.outcome == TxOutcome::unknown) {
                LOG_WRN("UART TX ended with backend status %d", completion.backend_status);
            }
        }
#if defined(CONFIG_ROBOT_REFEREE)
        referee.set_link(uart.state() == EndpointState::running);
        UartChunk chunk{};
        for (size_t i = 0; i < CONFIG_ROBOT_UART_RX_QUEUE_DEPTH && uart.try_receive(chunk); ++i) {
            referee.receive(chunk);
        }
        static auto referee_state = robot::device::Availability::link_down;
        const auto match = referee.latest(monotonic_us());
        if (match.state != referee_state) {
            referee_state = match.state;
            LOG_INF("Referee state: %d", static_cast<int>(referee_state));
        }
#endif
#endif
#if defined(CONFIG_ROBOT_M3508) || defined(CONFIG_ROBOT_REFEREE)
        k_msleep(1);
#else
        k_msleep(10);
#endif
    }
#endif
    return 0;
}
