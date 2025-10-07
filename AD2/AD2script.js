// I2C Slave
var byteArray = new Uint8Array(8);
byteArray[0] = 0;
byteArray[1] = 1;
byteArray[2] = 2;
byteArray[3] = 3;
SlaveConfig(-1, -1, byteArray, true);
SlaveStart(-1, true, true); // 7bit address or -1 to acknowledge any address, ACK RD, ACK WR
var adr, read;
while (wait()) {
  const ret = SlaveStatus(); // return id, data, acknowledge
  switch (ret[0]) {
    case 0: break; // nothing to do
    case 1: read = true; adr = ret[1]; print("0x" + adr.toString(16).toUpperCase(), "RD", ret[2] ? "ACK" : "NACK"); break;
    case 2: read = false; adr = ret[1]; print("0x" + adr.toString(16).toUpperCase(), "WR", ret[2] ? "ACK" : "NACK"); break;
    case 3: print("0x" + ret[1].toString(16).toUpperCase(), ret[2] ? "ACK" : "NACK"); break;
    default: return ret; // error like device disconnected
  }
  if (ret[0]) {
    if (read) SlaveRespond(0xAD); // respond to I2C read
    else SlaveReceive(true); // acknowledge I2C write
  }
}
SlaveStop();
