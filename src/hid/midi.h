#pragma once
#ifndef DSY_MIDI_H
#define DSY_MIDI_H

#include <stdint.h>
#include <stdlib.h>
#include <algorithm>
#include <cstring>
#include <stm32h7xx.h>
#include "per/uart.h"
#include "util/ringbuffer.h"
#include "util/FIFO.h"
#include "util/scopedirqblocker.h"
#include "hid/midi_parser.h"
#include "hid/usb_midi.h"
#include "sys/dma.h"
#include "sys/system.h"

namespace daisy
{
/** @brief   Transport layer for sending and receiving MIDI data over UART
 *  @details This is the mode of communication used for TRS and DIN MIDI
 *           There is an additional 2kB of RAM data used within this class
 *           for processing bulk data from the UART peripheral
 *  @ingroup midi
*/
class MidiUartTransport
{
  public:
    typedef void (*MidiRxParseCallback)(uint8_t* data,
                                        size_t   size,
                                        void*    context);

    MidiUartTransport() {}
    ~MidiUartTransport() {}

    /** @brief Configuration structure for UART MIDI */
    struct Config
    {
        UartHandler::Config::Mode       mode;
        UartHandler::Config::Peripheral periph;
        Pin                             rx;
        Pin                             tx;

        /** Pointer to buffer for DMA UART rx byte transfer in background.
         *
         *  @details By default this uses a shared buffer in DMA_BUFFER_MEM_SECTION,
         *           which can only be utilized for a single UART peripheral. To
         *           use MIDI with multiple UART peripherals, you must provide your own
         *           buffer, allocated to a DMA-capable memory section.
         */
        uint8_t* rx_buffer;

        /** Size in bytes of rx_buffer.
         *
         *  @details This size determines the maximum Rx bytes readable by the UART in the background.
         *           By default it's set to the size of the default shared rx_buffer (256 bytes).
         *           While much smaller sizes can be used, data can get missed if the buffer is too small.
         */
        size_t rx_buffer_size;

        UartHandler::Config::DmaStream rx_dma_stream;
        UartHandler::Config::DmaStream tx_dma_stream;

        // Declaration only - implementation in midi.cpp
        Config();
    };

    /** @brief Initialization of UART using config struct */
    inline void Init(Config config)
    {
        UartHandler::Config uart_config;

        //defaults
        uart_config.baudrate   = 31250;
        uart_config.stopbits   = UartHandler::Config::StopBits::BITS_1;
        uart_config.parity     = UartHandler::Config::Parity::NONE;
        uart_config.wordlength = UartHandler::Config::WordLength::BITS_8;

        //user settings
        uart_config.mode          = config.mode;
        uart_config.periph        = config.periph;
        uart_config.pin_config.tx = Pin(PORTX, 0);
        uart_config.pin_config.rx = Pin(PORTX, 0);
        if(uart_config.mode == UartHandler::Config::Mode::TX
           || uart_config.mode == UartHandler::Config::Mode::TX_RX)
        {
            uart_config.pin_config.tx = config.tx;
            uart_config.tx_dma_stream = config.tx_dma_stream;
        }
        if(uart_config.mode == UartHandler::Config::Mode::RX
           || uart_config.mode == UartHandler::Config::Mode::TX_RX)
        {
            uart_config.pin_config.rx = config.rx;
            uart_config.rx_dma_stream = config.rx_dma_stream;
        }


        rx_buffer      = config.rx_buffer;
        rx_buffer_size = config.rx_buffer_size;

        /** zero the buffer to ensure emptiness regardless of source memory */
        if(config.rx_buffer != nullptr)
        {
            std::fill(rx_buffer, rx_buffer + rx_buffer_size, 0);
        }

        uart_.Init(uart_config);

        // TX goes through the UART hardware FIFO instead of DMA: the DMA
        // scheduler in uart.cpp is shared by all UARTs and RX listen mode
        // keeps it busy forever, so DMA TX never starts
        instance_ = getInstance(config.periph);
        tx_head_  = 0;
        tx_tail_  = 0;
        if(instance_)
            enableFifo();
    }

    /** @brief Start the UART peripheral in listening mode.
     *  This will fill an internal data structure in the background */
    inline void StartRx(MidiRxParseCallback parse_callback, void* context)
    {
        parse_context_  = context;
        parse_callback_ = parse_callback;
        dsy_dma_clear_cache_for_buffer((uint8_t*)this,
                                       sizeof(MidiUartTransport));
        uart_.DmaListenStart(
            rx_buffer, rx_buffer_size, MidiUartTransport::rxCallback, this);
    }

    /** @brief returns whether the UART peripheral is actively listening in the background or not */
    inline bool RxActive() { return uart_.IsListening(); }

    /** @brief This is a no-op for UART transport - Rx is via DMA callback with circular buffer */
    inline void FlushRx() {}

    /** @brief Queues bytes for transmission (non-blocking)
     *  @details Bytes go to a software ring and are moved to the UART hardware
     *           FIFO as space is available. Call ProcessTx() regularly so the
     *           ring keeps draining. Bytes are dropped if the ring is full.
     */
    inline void Tx(uint8_t* buff, size_t size)
    {
        ScopedIrqBlocker block;
        for(size_t i = 0; i < size; i++)
        {
            const size_t next = (tx_head_ + 1) % kTxRingSize;
            if(next == tx_tail_)
                break; // Ring full
            tx_ring_[tx_head_] = buff[i];
            tx_head_           = next;
        }
        pumpTx();
    }

    /** @brief Moves pending bytes to the UART hardware FIFO, never blocks */
    inline void ProcessTx()
    {
        ScopedIrqBlocker block;
        pumpTx();
    }

    /** @brief sends the buffer of bytes out of the UART peripheral using DMA (non-blocking)
     *  @details Copies message to internal buffer to ensure DMA safety, then initiates DMA transfer.
     *           If DMA is busy, the UART handler will queue the transfer internally.
     */
    inline void DmaTx(uint8_t* buff, size_t size)
    {
        // Copy to persistent buffer to ensure DMA safety
        // Clamp size to buffer capacity to prevent memory corruption
        size_t safe_size
            = size <= sizeof(tx_dma_buffer_) ? size : sizeof(tx_dma_buffer_);
        memcpy(tx_dma_buffer_, buff, safe_size);
        uart_.DmaTransmit(tx_dma_buffer_, safe_size, nullptr, nullptr, nullptr);
    }

    /**
     * Send MIDI data to a specific virtual cable (port)
     * For UART, this ignores the cable number since there's only one output
     * @param cable_num Ignored for UART transport
     * @param buffer MIDI message bytes
     * @param size Size of the MIDI message
     */
    void Tx(uint8_t cable_num, uint8_t* buffer, size_t size)
    {
        // Ignore cable number for UART
        Tx(buffer, size);
    }

    /**
     * Send MIDI data using DMA to a specific virtual cable (port)
     * For UART, this ignores the cable number since there's only one output
     * @param cable_num Ignored for UART transport
     * @param buffer MIDI message bytes
     * @param size Size of the MIDI message
     */
    void DmaTx(uint8_t cable_num, uint8_t* buffer, size_t size)
    {
        // Ignore cable number for UART
        DmaTx(buffer, size);
    }

    // noop (only used for USB MIDI)
    inline void ProcessRx(){};

  private:
    UartHandler         uart_;
    uint8_t*            rx_buffer;
    size_t              rx_buffer_size;
    void*               parse_context_;
    MidiRxParseCallback parse_callback_;

    // DMA-safe buffer for transmission (MIDI messages are max 3 bytes)
    uint8_t tx_dma_buffer_[4];

    // Software TX ring, drained into the UART hardware FIFO
    static constexpr size_t kTxRingSize = 128;
    USART_TypeDef*          instance_   = nullptr;
    uint8_t                 tx_ring_[kTxRingSize];
    volatile size_t         tx_head_ = 0;
    volatile size_t         tx_tail_ = 0;

    // Caller must block IRQs
    inline void pumpTx()
    {
        if(!instance_)
            return;
        // A HAL re-init after a UART error clears FIFOEN
        if(!(instance_->CR1 & USART_CR1_FIFOEN))
            enableFifo();
        while(tx_tail_ != tx_head_ && (instance_->ISR & USART_ISR_TXE_TXFNF))
        {
            instance_->TDR = tx_ring_[tx_tail_];
            tx_tail_       = (tx_tail_ + 1) % kTxRingSize;
        }
    }

    inline void enableFifo()
    {
        // FIFOEN can only be written while the UART is disabled
        instance_->CR1 &= ~USART_CR1_UE;
        instance_->CR1 |= USART_CR1_FIFOEN;
        instance_->CR1 |= USART_CR1_UE;
    }

    static USART_TypeDef* getInstance(UartHandler::Config::Peripheral periph)
    {
        switch(periph)
        {
            case UartHandler::Config::Peripheral::USART_1: return USART1;
            case UartHandler::Config::Peripheral::USART_2: return USART2;
            case UartHandler::Config::Peripheral::USART_3: return USART3;
            case UartHandler::Config::Peripheral::UART_4: return UART4;
            case UartHandler::Config::Peripheral::UART_5: return UART5;
            case UartHandler::Config::Peripheral::USART_6: return USART6;
            case UartHandler::Config::Peripheral::UART_7: return UART7;
            case UartHandler::Config::Peripheral::UART_8: return UART8;
            default: return nullptr; // LPUART1 not supported here
        }
    }

    /** Static callback for Uart MIDI that occurs when
         *  new data is available from the peripheral.
         *  The new data is transferred from the peripheral to the
         *  MIDI instance's byte FIFO that feeds the MIDI parser.
         *
         *  TODO: Handle UartHandler errors better/at all.
         *  (If there is a UART error, there's not really any recovery
         *  option at the moment)
         */
    static void rxCallback(uint8_t*            data,
                           size_t              size,
                           void*               context,
                           UartHandler::Result res)
    {
        /** Read context as transport type */
        MidiUartTransport* transport
            = reinterpret_cast<MidiUartTransport*>(context);
        if(res == UartHandler::Result::OK)
        {
            if(transport->parse_callback_)
            {
                transport->parse_callback_(
                    data, size, transport->parse_context_);
            }
        }
    }
};

/**
    @brief Simple MIDI Handler \n
    Parses bytes from an input into valid MidiEvents. \n
    The MidiEvents fill a FIFO queue that the user can pop messages from.
    @author shensley
    @date March 2020
    @ingroup midi
*/
template <typename Transport>
class MidiHandler
{
  public:
    MidiHandler() {}
    ~MidiHandler() {}

    struct Config
    {
        typename Transport::Config transport_config;
    };

    /** Initializes the MidiHandler
     *  \param config Configuration structure used to define specifics to the MIDI Handler.
     */
    void Init(Config config)
    {
        config_ = config;
        transport_.Init(config_.transport_config);
        parser_.Init();
    }

    /** Starts listening on the selected input mode(s).
     * MidiEvent Queue will begin to fill, and can be checked with HasEvents() */
    void StartReceive()
    {
        transport_.StartRx(MidiHandler::ParseCallback, this);
    }

    /** Process any received MIDI messages
     *
     * For transports that require polling (like TinyUSB-based MIDI),
     * this method should be called regularly to process incoming MIDI data
     * and add parsed events to the internal queue.
     *
     * For callback-based transports (like UART), this method does nothing.
     */
    void ProcessReceive()
    {
        // Add protection against recursive calls or deadlocks
        static bool processing = false;

        // If we're already processing, don't try to re-enter
        if(processing)
            return;

        processing = true;
        transport_.ProcessRx();
        processing = false;
    }

    /** Start listening */
    void Listen()
    {
        // In case of UART Error, (particularly
        //  overrun error), UART disables itself.
        // Flush the buff, and restart.
        if(!transport_.RxActive())
        {
            parser_.Reset();
            transport_.FlushRx();
            StartReceive();
        }

        // For TinyUSB-based transports, also process any received data
        ProcessReceive();
    }

    /** Checks if there are unhandled messages in the queue
    \return True if there are events to be handled, else false.
     */
    bool HasEvents() const { return event_q_.GetNumElements() > 0; }

    bool RxActive() { return transport_.RxActive(); }

    /** Pops the oldest unhandled MidiEvent from the internal queue
    \return The event to be handled
     */
    MidiEvent PopEvent() { return event_q_.PopFront(); }


    uint32_t GetAndClearClockCount()
    {
        uint32_t count    = midi_clock_count_;
        midi_clock_count_ = 0;
        return count;
    }

    bool GetAndClearStartFlag()
    {
        bool started         = midi_start_received_;
        midi_start_received_ = false;
        return started;
    }
    bool GetAndClearContinueFlag()
    {
        bool continued          = midi_continue_received_;
        midi_continue_received_ = false;
        return continued;
    }

    /** SendMessage to cable 0
     * Send raw bytes as message
     * \param bytes Pointer to MIDI message bytes
     * \param size Number of bytes in the message
     */
    void SendMessage(uint8_t* bytes, size_t size)
    {
        transport_.Tx(bytes, size);
    }

    /** SendMessage with specific cable
     * Send raw bytes as message on a specific virtual cable
     * \param cable_num Cable number (0-15) for multi-cable devices
     * \param bytes Pointer to MIDI message bytes
     * \param size Number of bytes in the message
     * \note For non-USB transports, the cable number is ignored
     */
    void SendMessage(uint8_t cable_num, uint8_t* bytes, size_t size)
    {
        transport_.Tx(cable_num, bytes, size);
    }

    /** Moves pending output bytes out of the transport (UART: into the
     *  hardware FIFO). Non-blocking, call it regularly */
    void ProcessTx() { transport_.ProcessTx(); }

    /** Feed in bytes to parser state machine from an external source.
        Populates internal FIFO queue with MIDI Messages.

        \note  Normally application code won't need to use this method directly.
        \param byte MIDI byte to be parsed
    */
    void Parse(uint8_t byte)
    {
        if(byte == 0xF8)
        {
            midi_clock_count_++;
        }
        // Detect Start to reset clock count
        else if(byte == 0xFA)
        {
            midi_start_received_ = true;
            midi_clock_count_    = 0;
        }
        // Continue
        else if(byte == 0xFB)
        {
            midi_continue_received_ = true;
        }

        MidiEvent event;
        if(parser_.Parse(byte, &event))
        {
            event_q_.PushBack(event);
        }
    }

  private:
    Config               config_;
    Transport            transport_;
    MidiParser           parser_;
    FIFO<MidiEvent, 256> event_q_;
    volatile uint32_t    midi_clock_count_       = 0;
    volatile bool        midi_start_received_    = false;
    volatile bool        midi_continue_received_ = false;

    static void ParseCallback(uint8_t* data, size_t size, void* context)
    {
        MidiHandler* handler = reinterpret_cast<MidiHandler*>(context);
        for(size_t i = 0; i < size; i++)
        {
            handler->Parse(data[i]);
        }
    }
};

/**
 *  @{
 *  @ingroup midi
 *  @brief shorthand accessors for MIDI Handlers
 * */
using MidiUartHandler = MidiHandler<MidiUartTransport>;
using MidiUsbHandler  = MidiHandler<MidiUsbTransport>;

/** @} */
} // namespace daisy
#endif