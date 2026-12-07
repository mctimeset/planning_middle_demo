(function(root){
  'use strict';
  function number(value,digits=2){
    if(value==null||value==='')return '未记录';
    const n=Number(value);if(!Number.isFinite(n))return '未记录';
    const d=Math.max(0,Math.min(2,digits)),factor=10**d;
    const result=Math.sign(n)*Math.round((Math.abs(n)+Number.EPSILON)*factor)/factor;
    return String(Object.is(result,-0)?0:result);
  }
  function date(value){if(!value)return '未记录';const d=new Date(value);return Number.isNaN(d.getTime())?'时间格式无效':d.toLocaleString('zh-CN',{hour12:false});}
  function json(value){return JSON.stringify(value,(_,v)=>typeof v==='number'&&Number.isFinite(v)?Number(number(v)):v,2);}
  const api={number,date,json};root.DisplayFormat=api;
  if(typeof module!=='undefined')module.exports=api;
})(typeof window!=='undefined'?window:globalThis);
