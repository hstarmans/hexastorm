from amaranth import Cat, Elaboratable, Module, Mux, Signal
from amaranth.lib.io import Buffer

from .blocks.photodiode_debounce import PhotodiodeDebounce
from .config import Spi
from .luna.memory import TransactionalizedFIFO
from .resources import LaserscannerRecord


class Laserhead(Elaboratable):
    """
    Controller for laser scanning systems using a rotating mirror or prism.

    This module manages synchronization with a photodiode, precise timing of laser
    exposure, scanline processing from FIFO, and motor stepping logic. It supports
    single-facet and multi-facet scanning modes.

    Inputs:
        synchronize     -- Start/enable synchronization process.
        singlefacet     -- Limit operation to a single facet.
        expose_start    -- Start exposing scanlines.
        read_data       -- Data from scanline FIFO.
        empty           -- FIFO empty flag.
        enable_prism_in -- Enable signal for motor driver.
        lasers_in       -- 2-bit input to laser driver

    Outputs:
        synchronized    -- High when synchronized with photodiode signal.
        expose_finished -- High when all scanlines have been exposed.
        error           -- Indicates synchronization or data error.
        photodiode_t    -- High if photodiode triggered this cycle.
        read_en         -- Read enable signal for FIFO.
        read_commit     -- Commit current line in FIFO.
        step            -- Step signal for motor.
        dir             -- Stepper motor direction.
    """

    def __init__(self, plf_cfg):
        """
        plf_cfg  -- platform configuration
        """
        self.plf_cfg = plf_cfg
        hdl_cfg = plf_cfg.hdl_cfg
        laz_tim = self.plf_cfg.laser_timing

        # Control and status signals
        self.synchronize = Signal()
        self.synchronized = Signal()
        self.singlefacet = Signal()
        self.expose_start = Signal()
        self.expose_finished = Signal()
        self.error = Signal()
        self.process_lines = Signal()
        self.facet_period_ticks = Signal(hdl_cfg.mem_width)

        # Motor and laser control
        self.enable_prism_in = Signal()
        self.lasers_in = Signal(2)
        self.step = Signal()
        self.dir = Signal()

        # Photodiode signals
        self.photodiode_t = Signal()

        # FIFO memory interface (read)
        self.read_commit = Signal()
        self.read_en = Signal()
        self.read_data = Signal(hdl_cfg.mem_width)
        self.read_discard = Signal()
        self.empty = Signal()

        self.lh_rec = LaserscannerRecord()
        self.pd_db = PhotodiodeDebounce(
            n_low=laz_tim["photodiode_trigger_ticks"],
            n_high=laz_tim["photodiode_rearm_ticks"],
        )

    def elaborate(self, platform):
        m = Module()
        laz_tim = self.plf_cfg.laser_timing
        hdl_cfg = self.plf_cfg.hdl_cfg
        lh_rec = self.lh_rec

        enable_prism = Signal()
        lasers = Signal(2)

        m.d.comb += [
            lh_rec.en.eq(self.enable_prism_in | enable_prism),
            lh_rec.lasers.eq(self.lasers_in | lasers),
        ]

        if platform is not None:
            lh_pin = platform.request("laserscanner", dir="-")
            m.submodules += [
                lasers_buf := Buffer("o", lh_pin.lasers),
                pwm_buf := Buffer("o", lh_pin.pwm),
                en_buf := Buffer("o", lh_pin.en),
            ]
            m.d.comb += [
                lasers_buf.o.eq(self.lh_rec.lasers),
                pwm_buf.o.eq(self.lh_rec.pwm),
                en_buf.o.eq(self.lh_rec.en),
            ]

        # Photodiode debounce
        m.submodules.pd_db = pd_db = self.pd_db

        # Pulse generator for prism motor
        pwm_counter = Signal(range(laz_tim["motor_period"]))
        with m.If(pwm_counter == laz_tim["motor_period"] - 1):
            m.d.sync += [
                lh_rec.pwm.eq(~lh_rec.pwm),
                pwm_counter.eq(0),
            ]
        with m.Else():
            m.d.sync += pwm_counter.eq(pwm_counter + 1)

        # Photodiode edge detector:
        # Sets `photodiode_t` high if the photodiode
        # was low at any point during a tick window.
        # Used for photodiode test validation.
        phtd_cnt_max = laz_tim["facet_ticks"] * 2
        phtd_cnt = Signal(range(phtd_cnt_max))
        phtd_triggered = Signal()

        with m.If(phtd_cnt < (phtd_cnt_max - 1)):
            m.d.sync += [
                phtd_cnt.eq(phtd_cnt + 1),
                phtd_triggered.eq(phtd_triggered | ~pd_db.sync_level),
            ]
        with m.Else():
            m.d.sync += [
                self.photodiode_t.eq(phtd_triggered),
                phtd_cnt.eq(0),
                phtd_triggered.eq(0),
            ]

        # Detect rising edge on expose_start
        # On rising edge of expose_start: start printing and assert process_lines
        expose_start_prev = Signal()
        m.d.sync += expose_start_prev.eq(self.expose_start)

        with m.If(~expose_start_prev & self.expose_start):  # Rising edge
            m.d.sync += [
                self.process_lines.eq(1),
                self.expose_finished.eq(0),
            ]

        scanline_ticks = laz_tim["scanline_ticks"]

        # Step generator in raw FPGA clock ticks; +4 bits covers down to 1/16 step per scanline
        stephalfperiod = Signal(scanline_ticks.bit_length() + 4)
        stepcnt = Signal.like(stephalfperiod)

        # Laser FSM
        assert laz_tim["facets"] < 2**8, "too many facets"
        facetcnt = Signal(8)  # 1 byte, is sent back
        linecnt = Signal.like(facetcnt)

        # Auto-size the tickcounter
        tickcounter_max = max(laz_tim["spinup_ticks"], laz_tim["stable_ticks"])
        assert tickcounter_max < 2**32, "tickcounter too large"
        tickcounter = Signal(range(tickcounter_max + 1))

        fast_timeout_en = Signal()
        ever_synced = Signal()
        next_facetcnt = Signal.like(facetcnt)
        m.d.comb += next_facetcnt.eq(
            Mux(facetcnt == laz_tim["facets"] - 1, 0, facetcnt + 1)
        )

        read_data = self.read_data
        words_left = Signal(16)
        cur_event = Signal(32)
        next_event = Signal(32)
        has_next_event = Signal()
        line_tick = Signal(24)
        cur_intensity = Signal(8)
        sd_acc = Signal(8)

        # 1st-order Sigma-Delta PDM for 8-bit grayscale (0=off, 255=constant on, 1..254=PDM)
        event_hit = Signal()
        eff_intensity = Signal(8)
        sd_sum = Signal(9)
        pdm_on = Signal()
        m.d.comb += [
            event_hit.eq(line_tick == cur_event[8:32]),
            eff_intensity.eq(Mux(event_hit, cur_event[0:8], cur_intensity)),
            sd_sum.eq(sd_acc + eff_intensity),
            pdm_on.eq(
                Mux(eff_intensity == 255, 1, Mux(eff_intensity == 0, 0, sd_sum[8]))
            ),
        ]

        with m.FSM(init="RESET") as laserfsm:
            with m.State("RESET"):
                m.d.sync += [
                    self.error.eq(0),
                    self.synchronized.eq(0),
                    enable_prism.eq(0),
                    lasers.eq(0),
                    linecnt.eq(0),
                    fast_timeout_en.eq(0),
                    ever_synced.eq(0),
                ]
                m.next = "STOP"

            with m.State("STOP"):
                m.d.sync += [
                    fast_timeout_en.eq(0),
                    ever_synced.eq(0),
                    tickcounter.eq(0),
                    facetcnt.eq(0),
                    linecnt.eq(0),
                    stepcnt.eq(0),
                    self.synchronized.eq(0),
                    enable_prism.eq(0),
                    lasers.eq(0),
                    words_left.eq(0),
                    has_next_event.eq(0),
                    line_tick.eq(0),
                    cur_intensity.eq(0),
                    sd_acc.eq(0),
                    self.read_en.eq(0),
                    self.read_commit.eq(0),
                    self.read_discard.eq(0),
                ]
                with m.If(self.synchronize & (~self.error)):
                    # Error: photodiode cannot be high without active laser
                    with m.If(pd_db.sync_level == 0):
                        m.d.sync += [
                            self.error.eq(1),
                            self.process_lines.eq(0),
                        ]
                    with m.Else():
                        m.d.sync += [self.error.eq(0), enable_prism.eq(1)]
                        m.next = "SPINUP"

            with m.State("SPINUP"):
                with m.If(~self.synchronize):
                    m.d.sync += self.process_lines.eq(0)
                    m.next = "STOP"
                with m.Elif(tickcounter > laz_tim["spinup_ticks"] - 1):
                    # turn on single channel
                    m.d.sync += [
                        lasers.eq(0b10),
                        tickcounter.eq(0),
                    ]
                    m.next = "WAIT_STABLE"
                with m.Else():
                    m.d.sync += tickcounter.eq(tickcounter + 1)

            with m.State("WAIT_STABLE"):
                # Calculate constants for timeout (evaluated purely in python -> 0 LUTs)
                # Timeout limit for synchronization failure when fast_timeout_en is high
                # Note that that 10 facet ticks is too generous, facet correction doesn't allow a single failure
                # Once proper tuned, this is the case.
                syncfailed_sync_max = min(
                    round(10.1 * laz_tim["facet_ticks"]),
                    laz_tim["stable_ticks"],
                )

                # Mux to select active timeout limit based on our fast_timeout_en flag
                # The timeout check is enabled after the laser is synhronized.
                timeout_limit = Signal(range(tickcounter_max + 1))
                m.d.comb += timeout_limit.eq(
                    Mux(
                        fast_timeout_en,
                        syncfailed_sync_max,
                        laz_tim["stable_ticks"] - 1,
                    )
                )

                with m.If(~self.synchronize):
                    m.d.sync += self.process_lines.eq(0)
                    m.next = "STOP"

                # Timeout: photodiode didn't fall in time
                with m.Elif(tickcounter >= timeout_limit):
                    m.d.sync += [
                        self.error.eq(1),
                        self.process_lines.eq(0),
                    ]
                    m.next = "STOP"

                with m.Elif(pd_db.valid_pulse):
                    m.d.sync += [
                        tickcounter.eq(0),
                        lasers.eq(0),
                    ]

                    # Check if synchronization timing is within expected range
                    min_ticks = laz_tim["facet_ticks"] - laz_tim["jitter_sync_ticks"]
                    max_ticks = laz_tim["facet_ticks"] + laz_tim["jitter_sync_ticks"]
                    max_single_facet_ticks = round(1.5 * laz_tim["facet_ticks"])
                    within = (tickcounter >= min_ticks) & (tickcounter <= max_ticks)
                    with m.If(within):
                        m.d.sync += [
                            self.synchronized.eq(1),
                            ever_synced.eq(1),
                            self.facet_period_ticks.eq(Cat(facetcnt, tickcounter)),
                            facetcnt.eq(next_facetcnt),
                        ]

                        # Exit early if only a single facet should be scanned
                        with m.If(self.singlefacet & (facetcnt > 0)):
                            m.next = "WAIT_END"
                        # Exit if FIFO is empty or scanning is complete
                        with m.Elif(self.empty | ~self.process_lines):
                            m.next = "WAIT_END"
                        # Proceed to read instruction
                        with m.Elif((linecnt == facetcnt) | self.singlefacet):
                            m.d.sync += [
                                fast_timeout_en.eq(1),
                                self.read_en.eq(1),
                            ]
                            m.next = "READ_INSTRUCTION"
                        with m.Else():
                            m.next = "WAIT_END"
                    with m.Elif(ever_synced):
                        with m.If(tickcounter < max_single_facet_ticks):
                            m.d.sync += [
                                self.synchronized.eq(0),
                                self.facet_period_ticks.eq(Cat(facetcnt, tickcounter)),
                                facetcnt.eq(next_facetcnt),
                            ]
                            m.next = "WAIT_END"
                        with m.Else():
                            m.d.sync += [
                                self.synchronized.eq(0),
                                self.error.eq(1),
                                self.process_lines.eq(0),
                            ]
                            m.next = "STOP"
                    # Initial lock acquisition: phase still unknown
                    with m.Else():
                        m.d.sync += [
                            self.synchronized.eq(0),
                        ]
                        m.next = "WAIT_END"
                # No event yet, just increment tick counter
                with m.Else():
                    m.d.sync += tickcounter.eq(tickcounter + 1)

            with m.State("READ_INSTRUCTION"):
                m.d.sync += [
                    self.read_en.eq(0),
                    tickcounter.eq(tickcounter + 1),
                    linecnt.eq(facetcnt),
                ]
                instruction = read_data[:8]
                with m.Switch(instruction):
                    with m.Case(Spi.Instructions.scanline):
                        m.d.sync += [
                            self.dir.eq(read_data[8]),
                            words_left.eq(read_data[9:25]),
                            stephalfperiod.eq(read_data[25:]),
                        ]
                        m.next = "WAIT_FOR_DATA_RUN"
                    with m.Case(Spi.Instructions.last_scanline):
                        m.d.sync += [
                            self.expose_finished.eq(1),
                            self.read_commit.eq(1),
                            self.process_lines.eq(0),
                            linecnt.eq(0),
                        ]
                        m.next = "WAIT_END"
                    with m.Default():
                        m.d.sync += [
                            self.error.eq(1),
                            self.process_lines.eq(0),
                        ]
                        m.next = "STOP"

            with m.State("WAIT_FOR_DATA_RUN"):
                m.d.sync += [
                    tickcounter.eq(tickcounter + 1),
                    line_tick.eq(0),
                    cur_intensity.eq(0),
                    sd_acc.eq(0),
                    lasers.eq(0),
                ]
                start_threshold = int(laz_tim["start_frac"] * laz_tim["facet_ticks"])
                assert start_threshold > 0
                with m.If(tickcounter >= start_threshold):
                    with m.If(words_left > 0):
                        m.d.sync += [
                            cur_event.eq(read_data[0:32]),
                            next_event.eq(read_data[32:64]),
                            has_next_event.eq(1),
                            words_left.eq(words_left - 1),
                            self.read_en.eq(1),
                        ]
                    with m.Else():
                        m.d.sync += [
                            cur_event.eq(0xFFFFFFFF),
                            next_event.eq(0xFFFFFFFF),
                            has_next_event.eq(0),
                            self.read_en.eq(0),
                        ]
                    m.next = "DATA_RUN"

            with m.State("DATA_RUN"):
                m.d.sync += [
                    tickcounter.eq(tickcounter + 1),
                    self.read_en.eq(0),
                    line_tick.eq(line_tick + 1),
                ]

                with m.If(line_tick >= scanline_ticks):
                    m.d.sync += [
                        lasers.eq(0),
                        cur_intensity.eq(0),
                        sd_acc.eq(0),
                    ]

                    with m.If(words_left > 0):
                        m.d.sync += [
                            words_left.eq(words_left - 1),
                            self.read_en.eq(1),
                        ]
                        m.next = "DRAIN_WORDS"
                    with m.Else():
                        # Commit or discard based on configuration and FIFO status
                        with m.If(hdl_cfg.single_line & self.empty):
                            m.d.sync += self.read_discard.eq(1)
                        with m.Else():
                            m.d.sync += self.read_commit.eq(1)

                        m.next = "WAIT_END"

                with m.Else():
                    # Step orthogonal axis directly at FPGA clock resolution (0 = stationary)
                    with m.If(stephalfperiod != 0):
                        with m.If(stepcnt >= stephalfperiod):
                            m.d.sync += [self.step.eq(~self.step), stepcnt.eq(0)]
                        with m.Else():
                            m.d.sync += stepcnt.eq(stepcnt + 1)

                    # Apply active intensity via 1st-order Sigma-Delta PDM (0=off, 255=constant on)
                    m.d.sync += [
                        cur_intensity.eq(eff_intensity),
                        sd_acc.eq(
                            Mux(
                                (eff_intensity == 0) | (eff_intensity == 255),
                                0,
                                sd_sum[:8],
                            )
                        ),
                        lasers.eq(Mux(pdm_on, 0b11, 0b00)),
                    ]

                    # Advance event queue at matching FPGA clock tick
                    with m.If(event_hit):
                        with m.If(has_next_event):
                            m.d.sync += [
                                cur_event.eq(next_event),
                                has_next_event.eq(0),
                            ]
                        with m.Else():
                            with m.If(words_left > 0):
                                m.d.sync += [
                                    cur_event.eq(read_data[0:32]),
                                    next_event.eq(read_data[32:64]),
                                    has_next_event.eq(1),
                                    words_left.eq(words_left - 1),
                                    self.read_en.eq(1),
                                ]
                            with m.Else():
                                m.d.sync += cur_event.eq(0xFFFFFFFF)

            with m.State("DRAIN_WORDS"):
                m.d.sync += [
                    tickcounter.eq(tickcounter + 1),
                    lasers.eq(0),
                ]
                with m.If(words_left > 0):
                    m.d.sync += [
                        words_left.eq(words_left - 1),
                        self.read_en.eq(1),
                    ]
                with m.Else():
                    if hdl_cfg.single_line:
                        with m.If(self.read_en):
                            # Wait one cycle so `self.empty` reflects the final popped word
                            m.d.sync += self.read_en.eq(0)
                        with m.Else():
                            with m.If(self.empty):
                                m.d.sync += self.read_discard.eq(1)
                            with m.Else():
                                m.d.sync += self.read_commit.eq(1)
                            m.next = "WAIT_END"
                    else:
                        m.d.sync += [
                            self.read_en.eq(0),
                            self.read_commit.eq(1),
                        ]
                        m.next = "WAIT_END"

            with m.State("WAIT_END"):
                m.d.sync += [
                    tickcounter.eq(tickcounter + 1),
                ]
                # Decide whether to commit or discard the current line
                # 1. Assume: The transactionalFIFO holds three committed blocks sequentially:
                #    [random line, empty line, full line].
                # 2. Read Cycle: The consuming logic reads all blocks in order.
                # 3. Loop Trigger: If 'single_line' is active, the logic prevents the official
                #    read pointer from advancing permanently. When the consumer hits the
                #    FIFO-Empty status (immediately after reading the 'full' line), the system
                #    automatically forces the read pointer to roll back to the start of the
                #    last successfully read block.
                # Result: The 'full' line repeats indefinitely until 'single_line' is deactivated.
                with m.If(hdl_cfg.single_line & self.empty):
                    m.d.sync += self.read_discard.eq(0)
                with m.Else():
                    m.d.sync += self.read_commit.eq(0)

                # -1 as you count till range-1 in python
                # -2 as you need 1 tick to process
                # Account for photodiode debounce latency so the laser is on in time
                exposure_end = round(
                    laz_tim["facet_ticks"]
                    - laz_tim["jitter_sync_ticks"]
                    - laz_tim["photodiode_trigger_ticks"]
                    - 2
                )
                # If user disables synchronization, stop immediately
                with m.If(~self.synchronize):
                    m.d.sync += self.process_lines.eq(0)
                    m.next = "STOP"
                # Early photodiode pulse during WAIT_END: reset tickcounter and keep facetcnt aligned
                with m.Elif(pd_db.valid_pulse):
                    m.d.sync += [
                        tickcounter.eq(0),
                        lasers.eq(0),
                        self.synchronized.eq(0),
                    ]
                    with m.If(ever_synced):
                        m.d.sync += [
                            self.facet_period_ticks.eq(Cat(facetcnt, tickcounter)),
                            facetcnt.eq(next_facetcnt),
                        ]
                with m.Elif(tickcounter >= exposure_end):
                    m.d.sync += lasers.eq(0b10)
                    m.next = "WAIT_STABLE"
                with m.Else():
                    m.d.sync += lasers.eq(0b00)

        if self.plf_cfg.test:
            self.stephalfperiod = stephalfperiod
            self.tickcounter = tickcounter
            self.line_tick = line_tick
            self.facetcnt = facetcnt
            self.linecnt = linecnt
            self.laserfsm = laserfsm
        return m


class DiodeSimulator(Laserhead):
    """
    Simulates a photodiode signal for testing laserhead behavior in a controlled environment.

    The photodiode goes low (active) only when the prism motor is enabled
    and at least one laser channel is on, mimicking real-world diode triggering.
    Optionally includes transactional FIFO buffers for scanline data emulation.
    The lasers or prism are on if they are either turned on by an external process
    or by the laserhead.
    """

    def __init__(self, plf_cfg, addfifo=True):
        """
        plf_cfg  -- platform configuration
        """
        super().__init__(plf_cfg)
        self.plf_cfg = plf_cfg

        self.addfifo = addfifo

    def elaborate(self, platform):
        m = super().elaborate(platform)
        hdl_cfg = self.plf_cfg.hdl_cfg
        laz_tim = self.plf_cfg.laser_timing

        lh_rec = self.lh_rec
        pd_db = self.pd_db

        diode_cnt = Signal(range(laz_tim["facet_ticks"]))
        self.diode_cnt = diode_cnt

        if self.addfifo:
            # FIFO 1:
            fifo = TransactionalizedFIFO(
                width=hdl_cfg.mem_width, depth=hdl_cfg.mem_depth
            )
            m.submodules.fifo = fifo
            self.fifo = fifo

            m.d.comb += [
                fifo.read_commit.eq(self.read_commit),
                fifo.read_en.eq(self.read_en),
                fifo.read_discard.eq(self.read_discard),
                self.empty.eq(fifo.empty),
                self.read_data.eq(fifo.read_data),
            ]

        with m.If(diode_cnt == (laz_tim["facet_ticks"] - 1)):
            m.d.sync += [
                pd_db.raw.eq(~(lh_rec.en & (lh_rec.lasers.any()))),
                diode_cnt.eq(0),
            ]
        with m.Elif(diode_cnt > (laz_tim["facet_ticks"] - 5)):
            m.d.sync += [
                pd_db.raw.eq(~(lh_rec.en & (lh_rec.lasers.any()))),
                diode_cnt.eq(diode_cnt + 1),
            ]
        with m.Else():
            m.d.sync += [
                diode_cnt.eq(diode_cnt + 1),
                pd_db.raw.eq(1),
            ]
        return m
