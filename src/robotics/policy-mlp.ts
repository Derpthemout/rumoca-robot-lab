/** Two-layer tanh MLP: action = tanh(W2 tanh(W1 x + b1) + b2). Parameters are stored flat, row-major. */
export interface MlpShape {inputs:number;hidden:number;outputs:number}

export function parameterCount({inputs,hidden,outputs}:MlpShape){return hidden*inputs+hidden+outputs*hidden+outputs;}

function split(shape:MlpShape,params:ArrayLike<number>){
  const {inputs,hidden,outputs}=shape;
  if(params.length!==parameterCount(shape))throw Error('MLP parameter count does not match its shape');
  let o=0;const take=(n:number)=>{const v=Array.from({length:n},(_,i)=>params[o+i]);o+=n;return v;};
  return {w1:take(hidden*inputs),b1:take(hidden),w2:take(outputs*hidden),b2:take(outputs)};
}

/** Training-runtime forward pass in float64. */
export function mlpForward(shape:MlpShape,params:ArrayLike<number>,x:ArrayLike<number>):number[]{
  const {inputs,hidden,outputs}=shape,{w1,b1,w2,b2}=split(shape,params);
  if(x.length!==inputs)throw Error('MLP input size mismatch');
  const h=Array.from({length:hidden},(_,j)=>{let s=b1[j];for(let i=0;i<inputs;i++)s+=w1[j*inputs+i]*x[i];return Math.tanh(s);});
  return Array.from({length:outputs},(_,k)=>{let s=b2[k];for(let j=0;j<hidden;j++)s+=w2[k*hidden+j]*h[j];return Math.tanh(s);});
}

// Minimal protobuf writer for the ONNX ModelProto subset used here.
class Writer {
  private bytes:number[]=[];
  private varint(v:number|bigint){let n=BigInt(v);if(n<0n)n+=1n<<64n;do{let b=Number(n&0x7fn);n>>=7n;if(n)b|=0x80;this.bytes.push(b);}while(n);}
  private key(field:number,wire:number){this.varint(field<<3|wire);}
  int(field:number,v:number){this.key(field,0);this.varint(v);return this;}
  bytesField(field:number,v:Uint8Array){this.key(field,2);this.varint(v.length);for(const b of v)this.bytes.push(b);return this;}
  string(field:number,v:string){return this.bytesField(field,new TextEncoder().encode(v));}
  message(field:number,w:Writer){return this.bytesField(field,w.finish());}
  finish(){return Uint8Array.from(this.bytes);}
}

const FLOAT=1;
function tensor(name:string,dims:number[],values:number[]){
  const raw=new Uint8Array(new Float32Array(values).buffer);
  const t=new Writer();
  for(const d of dims)t.int(1,d);
  return t.int(2,FLOAT).string(8,name).bytesField(9,raw);
}
function valueInfo(name:string,dims:(number|string)[]){
  const shape=new Writer();
  for(const d of dims)shape.message(1,typeof d==='number'?new Writer().int(1,d):new Writer().string(2,d));
  const tensorType=new Writer().int(1,FLOAT).message(2,shape);
  return new Writer().string(1,name).message(2,new Writer().message(1,tensorType));
}
function node(op:string,inputs:string[],outputs:string[],name:string,transB=false){
  const n=new Writer();
  for(const i of inputs)n.string(1,i);
  for(const o of outputs)n.string(2,o);
  n.string(3,name).string(4,op);
  if(transB)n.message(5,new Writer().string(1,'transB').int(20,2).int(3,1));
  return n;
}

/** ONNX opset 13 graph with input `observation` [N, inputs] and output `action` [N, outputs]. */
export function exportMlpOnnx(shape:MlpShape,params:ArrayLike<number>,producer='rumoca-robot-lab'):Uint8Array{
  const {inputs,hidden,outputs}=shape,{w1,b1,w2,b2}=split(shape,params);
  const graph=new Writer()
    .message(1,node('Gemm',['observation','w1','b1'],['h0'],'layer1',true))
    .message(1,node('Tanh',['h0'],['h1'],'tanh1'))
    .message(1,node('Gemm',['h1','w2','b2'],['y0'],'layer2',true))
    .message(1,node('Tanh',['y0'],['action'],'tanh2'))
    .string(2,'residual_policy')
    .message(5,tensor('w1',[hidden,inputs],w1)).message(5,tensor('b1',[hidden],b1))
    .message(5,tensor('w2',[outputs,hidden],w2)).message(5,tensor('b2',[outputs],b2))
    .message(11,valueInfo('observation',['N',inputs]))
    .message(12,valueInfo('action',['N',outputs]));
  return new Writer().int(1,8).string(2,producer).message(7,graph)
    .message(8,new Writer().string(1,'').int(2,13)).finish();
}
