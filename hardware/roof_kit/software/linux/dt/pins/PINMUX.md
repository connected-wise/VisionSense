| Module name | Pin | SoC side | Status | Direction | Pull | RK-CAR | Developer kit | Source |
|---|---|---|---|---|---|---|---|---|
| I2C1 | K5, L8 | i2c1 | assumed | open-drain | external | test points only | carrier EEPROM 0x56 | public tree: carrier EEPROM on i2c@810c640000 |
| I2C2 | J61, K61 | i2c2 | assumed | open-drain | external | EEPROM, TPM, expander, INA219, PD controller | module power monitor and carrier INA238 | public tree: INA3221 0x40 on i2c@c600000; 40 pin header pads gen2_i2c |
| I2C3 | F53, E53 |  | open | open-drain | external | SFP+ cage J12 | not named in the public tree |  |
| I2C4 | D61, E60 |  | open | open-drain | external | camera multiplexer U43 at 0x70 | not named in the public tree |  |
| I2C5 | A53, C53 |  | open | open-drain | external | J16 and J17 | not named in the public tree |  |
| I2C7 | E27, E26 |  | open | open-drain | external | RK-NET switch 0x5F and EEPROM | not named in the public tree |  |
| SPI1 | J57, E55, B56, A56, D55 | spi0 | sourced | mixed | none | radar R0 on CS0, R1 on CS1 | 40 pin header | jetson-gpio pin table: pads PJ.07 PK.00 to PK.03; tegra264.dtsi: spi0 has the SPI1 clock |
| SPI2 | E61, D60, D62, F60 | spi1 | assumed | mixed | none | radar R2 on CS0 | camera connector | pinctrl-tegra264.c: SPI2 pads have only CS0, like the module; tegra264.dtsi: spi1 has the SPI2 clock |
| SPI3 | F55, C57, E56, D56, G56 | spi2 | excerpt | mixed | none | radar R3 on CS0, R4 on second chip select | safety controller | forum excerpt: SPI3 is spi@810c440000; pinctrl-tegra264.c names the second select spi3_cs3 |
| UART1 | K53, K54 | uart9 | sourced | mixed | none | test points only | 40 pin header | jetson-gpio pin table: UART9 pads |
| UART2 | C56, C58 | uart10 | excerpt | mixed | none | RK-NAV 921600 baud | enabled in the public tree | forum excerpt: UART2 is serial@810c540000 |
| UART3 | H62, K60 | uart0 | excerpt | mixed | none | debug console 115200 baud | debug console | forum excerpt: UART3 is serial@c5f0000 |
| UART5 | H58, J58 | uart5 | excerpt | mixed | none | RK-PWR 921600 baud | Bluetooth on M.2 key E | forum excerpt: UART5 is serial@810c510000; public M.2 key E overlay uses the uart5 pads |
| GPIO01 | J4 |  | open | input | none | RK-NET power good | not named in the public tree |  |
| GPIO21 | B58 |  | open | input | up | RK-NET present, low when fitted | not named in the public tree |  |
| GPIO49 | G6 |  | open | input | none | SFP+ module absent, high when empty | not named in the public tree |  |
| GPIO50 | J18 |  | open | input | none | radar R0 interrupt, low active | not named in the public tree |  |
| GPIO59 | H5 |  | open | input | none | radar R1 interrupt, low active | not named in the public tree |  |
| GPIO60 | K6 |  | open | input | none | radar R2 interrupt, low active | not named in the public tree |  |
| GPIO63 | J5 |  | open | input | none | radar R3 interrupt, low active | not named in the public tree |  |
| GPIO58 | G19 |  | open | input | none | radar R4 interrupt, low active | I2S3 port of the reference carrier |  |
| GPIO57 | G18 |  | open | input | none | PPS input, rising edge | I2S3 port of the reference carrier |  |
| GPIO61 | H16 |  | open | input | none | switch reset, high holds the switch in reset, never drive high at boot | I2S3 port of the reference carrier |  |
| GPIO62 | H17 |  | open | input | up | switch interrupt, low active | I2S3 port of the reference carrier |  |
| GPIO45 | B54 |  | open | input | down | camera sync fallback, not used | not named in the public tree |  |
| GPIO46 | A54 |  | open | input | down | camera sync fallback, not used | not named in the public tree |  |
| GPIO47 | C4 |  | open | input | down | camera sync fallback, not used | not named in the public tree |  |
| GPIO48 | D5 |  | open | input | down | camera sync fallback, not used | not named in the public tree |  |
| CAN2_DIN | F58 |  | sourced | input | none | second PPS wire | 40 pin header, CAN | jetson-gpio pin table: pad PAD.01. The kernel GPIO driver has no port AD, so Linux cannot use it as an interrupt |
| CAN2_DOUT | D59 |  | sourced | unused | down | not used | 40 pin header, CAN | jetson-gpio pin table: pad PAD.00 |
| GPIO17 | A62 |  | open | unused | none | memory strap, not connected | frame sync |  |
| GPIO37 | A39 |  | open | unused | none | memory strap, not connected | frame sync |  |
| GPIO38 | E59 |  | open | unused | none | memory strap, not connected | frame sync |  |
| GPIO42 | F59 |  | open | unused | none | memory strap, not connected | frame sync |  |
| FAN_PWM | K62 | pwm4 | assumed | output | none | J15 inside fan, high is on | module fan | public tree: pwm-fan on pwm@c6a0000 |
| FAN_TACH | E54 |  | assumed | input | up | J15 speed of the inside fan | module fan | public tree: tachometer@810c5c0000 |
